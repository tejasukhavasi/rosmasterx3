"""Qwen on this Mac: finds who you mean, and tells two people apart by pictures.

Text and reference pictures that stay the same are read once and reused, and the answer
is read straight from the model's first word, so one question takes about 0.15 s.
People are compared by pictures, not by colour words: the camera's colours are poor and
the model named the same top pink in one crop and purple in another.
"""
import copy
import re

import mlx.core as mx
from mlx_vlm import load
from mlx_vlm.models.cache import make_prompt_cache
from mlx_vlm.utils import prepare_inputs

MODEL = "mlx-community/Qwen3.5-2B-MLX-4bit"
PIC = "<|vision_start|><|image_pad|><|vision_end|>"
USER, END = "<|im_start|>user\n", "<|im_end|>\n<|im_start|>assistant\n<think>\n\n</think>\n\n"
CROP = (96, 192)
WHICH = ("Which person is this, 1 or 2? Compare the shape and pattern of the clothes, hair and build. "
         "Colours may be wrong. Reply 1 or 2 only.")


class Vlm(object):
    def __init__(self, name=MODEL):
        self.model, self.proc = load(name)
        self.proc.image_processor.min_pixels = CROP[0] * CROP[1]     # don't enlarge small crops
        self.tok, self.lm = self.proc.tokenizer, self.model.language_model
        first = lambda words: mx.array([self.tok.encode(w, add_special_tokens=False)[0] for w in words])
        self.yes, self.no = first(("yes", "Yes")), first(("no", "No"))
        self.one, self.two = first(("1", " 1")), first(("2", " 2"))
        self.saved, self.saved_refs = {}, {}

    def _remember(self, text):
        """Read fixed text once; later questions start from a copy of that state."""
        if text not in self.saved:
            ids = mx.array([self.tok.encode(text, add_special_tokens=False)])
            n, cache = ids.shape[1], make_prompt_cache(self.lm)
            pos = mx.broadcast_to(mx.arange(n)[None, None], (3, 1, n))
            self.lm(inputs=ids, inputs_embeds=self.model.get_input_embeddings(ids, None).inputs_embeds,
                    cache=cache, position_ids=pos)
            mx.eval([c.state for c in cache])
            self.saved[text] = (cache, n)
        cache, n = self.saved[text]
        return copy.deepcopy(cache), n

    def _start(self, text, img, answer=""):
        before = USER + text
        x = prepare_inputs(self.proc, images=[img], prompts=before + PIC + END + answer)
        ids = x["input_ids"]
        e = self.model.get_input_embeddings(ids, x["pixel_values"], **{
            k: v for k, v in x.items() if k not in ("input_ids", "pixel_values", "attention_mask")})
        extra = {k: v for k, v in e.to_dict().items() if k != "inputs_embeds" and v is not None}
        cache, n = self._remember(before)
        out = self.lm(inputs=ids[:, n:], inputs_embeds=e.inputs_embeds[:, n:], cache=cache, **extra)
        return out.logits[:, -1], cache, extra.get("rope_deltas")

    def _write(self, text, img, answer, limit, stop=None):
        logits, cache, delta = self._start(text, img, answer)
        out = []
        while len(out) < limit:
            y = mx.argmax(logits, axis=-1)
            out.append(y.item())
            if out[-1] == self.tok.eos_token_id or (stop and stop in self.tok.decode(out)):
                break
            kw = {"rope_deltas": delta} if delta is not None else {}
            logits = self.lm(inputs=y[None], cache=cache, **kw).logits[:, -1]
        return self.tok.decode([t for t in out if t != self.tok.eos_token_id]).strip()

    def locate(self, who, frame):
        """Box (pixels) of `who` in a full picture, or None. May invent one: check it against real people."""
        t = self._write('Locate %s. Reply with JSON only: {"bbox_2d":[x1,y1,x2,y2]}' % who, frame.resize((320, 256)),
                        '{"bbox_2d": [', 24, "]")
        n = [float(v) for v in re.findall(r"\d+(?:\.\d+)?", t)][:4]
        w, h = frame.size
        if len(n) < 4 or n[2] <= n[0] or n[3] <= n[1]:
            return None
        return n[0] * w / 1000, n[1] * h / 1000, n[2] * w / 1000, n[3] * h / 1000

    def matches(self, who, crop):
        """How sure the model is that this crop shows `who` (your words): > 0 yes, < 0 no."""
        logits, _, _ = self._start("Does this picture show %s? Reply yes or no only." % who, crop.resize(CROP))
        l = logits[0]
        return float((mx.max(l[self.yes]) - mx.max(l[self.no])).item())

    def _embed(self, x):
        extra = {k: v for k, v in x.items() if k not in ("input_ids", "pixel_values", "attention_mask")}
        return self.model.get_input_embeddings(x["input_ids"], x["pixel_values"], **extra)

    def _one_or_two(self, first, second, crop):
        """> 0: the crop is more like person 1 (pictures `first`) than person 2."""
        before = USER + "Person 1: " + PIC * len(first) + "\nPerson 2: " + PIC * len(second) + "\n" + WHICH
        key = tuple(im.tobytes() for im in first + second)
        if key not in self.saved_refs:                      # look at the reference pictures once
            y = prepare_inputs(self.proc, images=first + second, prompts=before)
            e, cache = self._embed(y), make_prompt_cache(self.lm)
            self.lm(inputs=y["input_ids"], inputs_embeds=e.inputs_embeds, cache=cache,
                    **{k: v for k, v in e.to_dict().items() if k != "inputs_embeds" and v is not None})
            mx.eval([c.state for c in cache])
            if len(self.saved_refs) > 6:
                self.saved_refs.clear()
            self.saved_refs[key] = (cache, y["input_ids"].shape[1])
        cache, n = self.saved_refs[key]
        x = prepare_inputs(self.proc, images=first + second + [crop], prompts=before + PIC + END)
        tail = x["input_ids"][:, n:]
        new = self._embed(prepare_inputs(self.proc, images=[crop], prompts=PIC)).inputs_embeds
        words = self.model.get_input_embeddings(tail, None).inputs_embeds
        pos, delta = self.lm.get_rope_index(x["input_ids"], x["image_grid_thw"], None, None)
        l = self.lm(inputs=tail, inputs_embeds=mx.concatenate([new, words[:, new.shape[1]:]], axis=1),
                    cache=copy.deepcopy(cache), position_ids=pos[..., n:], rope_deltas=delta).logits[0, -1]
        return float((mx.max(l[self.one]) - mx.max(l[self.two])).item())

    def compare(self, target, others, crop):
        """> 0: more like the target than like the others. All arguments are pictures.
        Asked both ways round, because on its own the model nearly always answers "2"."""
        small = lambda ims: [im.resize(CROP) for im in ims]
        t, o, c = small(target), small(others), crop.resize(CROP)
        return (self._one_or_two(t, o, c) - self._one_or_two(o, t, c)) / 2.0
