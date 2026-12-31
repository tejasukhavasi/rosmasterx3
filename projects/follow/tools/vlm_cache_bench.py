#!/usr/bin/env python3
"""Runs ON THE MAC. Does reusing the fixed question text make the VLM faster?

    .venv/bin/python projects/follow/tools/vlm_cache_bench.py [model]

Text can only be reused if it comes BEFORE the picture, so this compares:
picture first, text first, text first and reused, then shorter answers and
small crops. One picture per question throughout, same frames as vlm_bench.py.
"""
import copy
import re
import statistics as st
import sys
import time

import mlx.core as mx
from mlx_vlm import load
from mlx_vlm.models.cache import make_prompt_cache
from mlx_vlm.utils import prepare_inputs
from PIL import Image

from vlm_bench import PERSON, REC, iou

NAME = sys.argv[1] if len(sys.argv) > 1 else "mlx-community/Qwen3.5-2B-MLX-4bit"
PIC = "<|vision_start|><|image_pad|><|vision_end|>"
THINK = "<think>\n\n</think>\n\n" if "3.5" in NAME else ""
model, proc = load(NAME)
tok = proc.tokenizer
lm = model.language_model


def clone(cache):
    """A private copy, so every picture starts from the same remembered text."""
    return copy.deepcopy(cache)


def prefill(text):
    """Read the fixed text once. Returns (cache, number of tokens)."""
    ids = mx.array([tok.encode(text, add_special_tokens=False)])
    cache = make_prompt_cache(lm)
    n = ids.shape[1]
    pos = mx.broadcast_to(mx.arange(n)[None, None], (3, 1, n))
    lm(inputs=ids, inputs_embeds=model.get_input_embeddings(ids, None).inputs_embeds, cache=cache, position_ids=pos)
    mx.eval([c.state for c in cache])
    return cache, n


def ask(prompt, img, max_tokens, stop=None, saved=None):
    t0 = time.perf_counter()
    x = prepare_inputs(proc, images=[img], prompts=prompt)
    ids = x["input_ids"]
    e = model.get_input_embeddings(ids, x["pixel_values"],
                                   **{k: v for k, v in x.items() if k not in ("input_ids", "pixel_values", "attention_mask")})
    extra = {k: v for k, v in e.to_dict().items() if k != "inputs_embeds" and v is not None}
    emb = e.inputs_embeds
    p, cache = 0, None
    if saved:
        cache, p = clone(saved[0]), saved[1]
    else:
        cache = make_prompt_cache(lm)
    logits = lm(inputs=ids[:, p:], inputs_embeds=emb[:, p:], cache=cache, **extra).logits
    y = mx.argmax(logits[:, -1], axis=-1)
    mx.eval(y)
    first = time.perf_counter() - t0
    out = [y.item()]
    delta = extra.get("rope_deltas")
    text = tok.decode(out)
    while len(out) < max_tokens and not (stop and stop in text) and out[-1] != tok.eos_token_id:
        y = mx.argmax(lm(inputs=y[None], cache=cache, **({"rope_deltas": delta} if delta is not None else {})).logits[:, -1], axis=-1)
        mx.eval(y)
        out.append(y.item())
        text = tok.decode(out)
    return dict(text=text, first=first, total=time.perf_counter() - t0, tokens=ids.shape[1], read=ids.shape[1] - p, out=len(out))


def show(name, rs, right):
    print("%-34s %4.0f ms  worst %4.0f  first word %4.0f  tokens read %3d of %3d, written %2d  right %s" % (
        name, st.median(r["total"] for r in rs) * 1e3, max(r["total"] for r in rs) * 1e3, st.median(r["first"] for r in rs) * 1e3,
        st.median(r["read"] for r in rs), st.median(r["tokens"] for r in rs), st.median(r["out"] for r in rs), right), flush=True)


frames = {k: Image.open("%s/%03d-color.jpg" % (REC, k)).convert("RGB") for k in PERSON}
small = {k: f.resize((320, 256)) for k, f in frames.items()}
BOX = 'Locate the person in dark trousers. Reply with JSON only: {"bbox_2d":[x1,y1,x2,y2]}'
EDGE = 'Locate the person in dark trousers. Reply with the left and right edge only: {"x":[x1,x2]}'
YES = "Does this picture show a person wearing dark trousers? Reply yes or no only."
END = "<|im_end|>\n<|im_start|>assistant\n" + THINK
USER = "<|im_start|>user\n"


def numbers(t):
    return [float(v) for v in re.findall(r"\d+(?:\.\d+)?", t)]


def box_ok(k, t):
    n = numbers(t)[:4]
    return len(n) == 4 and iou((n[0] * .64, n[1] * .48, n[2] * .64, n[3] * .48), PERSON[k]) >= .5


def edge_ok(k, t):
    n = numbers(t)[:2]
    if len(n) < 2:
        return False
    a, b, (c, _, d, _) = n[0] * .64, n[1] * .64, PERSON[k]
    return max(0, min(b, d) - max(a, c)) / (max(b, d) - min(a, c)) >= .5


def box_run(name, prompt, saved=None, n=24, ok=box_ok):
    ask(prompt, small[0], 2, saved=saved)                    # warm up
    rs = {k: ask(prompt, im, n, "]", saved) for k, im in small.items()}
    if "edge" in name:
        print("  edge answers:", [(k, r["text"]) for k, r in rs.items()][:4])
    show(name, list(rs.values()), "%d/%d" % (sum(ok(k, r["text"]) for k, r in rs.items()), len(rs)))
    return [r["text"] for r in rs.values()]


print("model", NAME)
box_run("box, picture first (as before)", USER + PIC + BOX + END + '{"bbox_2d": [')
after = PIC + END + '{"bbox_2d": ['
a = box_run("box, text first", USER + BOX + after)
t0 = time.perf_counter()
saved = prefill(USER + BOX)
print("  reading the fixed text once: %d tokens, %.0f ms" % (saved[1], (time.perf_counter() - t0) * 1e3))
b = box_run("box, text first and reused", USER + BOX + after, saved)
# Splitting the text rounds slightly differently, so allow tiny shifts but report them.
shift = [max(abs(u - v) for u, v in zip(numbers(p)[:4], numbers(q)[:4])) for p, q in zip(a, b)]
print("  largest shift of any box edge from reusing the text: %.1f%% of the picture" % (max(shift) / 10))
box_run("left/right edge only, text reused", USER + EDGE + PIC + END + '{"x": [', prefill(USER + EDGE), 12, edge_ok)

saved = prefill(USER + YES)
people = [(True, f.crop(PERSON[k])) for k, f in frames.items()]
others = [(False, frames[64].crop(b)) for b in ((0, 0, 225, 400), (245, 60, 350, 270), (425, 230, 500, 350), (300, 340, 420, 480))]
for name, keep in (("crop yes/no, text reused", None), ("crop yes/no, text reused, tiny", 96 * 192)):
    if keep:
        proc.image_processor.min_pixels = keep          # otherwise small crops are blown up again
    side = (96, 192) if keep else (192, 384)
    p = USER + YES + PIC + END
    ask(p, people[0][1].resize(side), 1, saved=saved)
    rs = [(want, ask(p, im.resize(side), 1, saved=saved)) for want, im in people + others]
    show(name, [r for _, r in rs], "%d/%d" % (sum(r["text"].strip().lower().startswith("yes" if w else "no") for w, r in rs), len(rs)))
