#!/usr/bin/env python3
"""Runs ON THE MAC. Times a vision-language model on saved robot frames.

    .venv/bin/python projects/follow/tools/vlm_bench.py mlx-community/Qwen3-VL-2B-Instruct-4bit

Three kinds of question, because they cost very different amounts of time:
  box   "where is the person?"            answer is four numbers, about 15 tokens
  pick  "which numbered box is the X?"    answer is one digit
  same  "is this the same person?"        two cropped pictures, answer yes/no

Times are whole round trips in this process: picture in memory -> answer text.
Camera, Wi-Fi and JPEG decoding are not included. Frames come from pi_reports/
(not in git). Person boxes below were read off the frames by eye.
"""
import json
import os
import re
import statistics as st
import subprocess
import sys
import time

from PIL import Image, ImageDraw, ImageFont
from mlx_vlm import load, stream_generate
import mlx.core as mx
from mlx_vlm.prompt_utils import apply_chat_template
from mlx_vlm.utils import prepare_inputs

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
REC = os.path.join(ROOT, "pi_reports", "rec-180603")
PERSON = {0: (470, 0, 605, 320), 8: (305, 0, 443, 322), 16: (262, 0, 425, 338), 24: (213, 0, 415, 367),
          32: (187, 0, 418, 395), 40: (280, 0, 430, 330), 48: (293, 0, 402, 318), 56: (400, 0, 505, 315),
          64: (500, 0, 640, 317)}
OTHERS = [("cabinet", (0, 0, 225, 270)), ("door", (245, 100, 350, 220)), ("ball", (494, 313, 526, 347)),
          ("machine", (425, 280, 505, 312))]
SIZES = [(448, 320), (320, 256)]        # 640x480 took 2-4.5 s in low power mode: too slow to be useful


def iou(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    i = max(0, w) * max(0, h)
    area = lambda r: (r[2] - r[0]) * (r[3] - r[1])
    return i / float(area(a) + area(b) - i)


def numbered(img, k):
    """Draw numbered boxes; the order changes from frame to frame. Returns (picture, {name: number})."""
    things = OTHERS + [("person", PERSON[k])]
    r = (k // 8) % len(things)
    things = things[r:] + things[:r]
    img = img.copy()
    d = ImageDraw.Draw(img)
    font = ImageFont.load_default(30)
    for n, (_, b) in enumerate(things, 1):
        d.rectangle(b, outline=(255, 255, 0), width=3)
        # Label beside the box, never on top of what is in it (it once hid the ball).
        x = b[2] + 4 if b[2] + 30 < img.width else b[0] - 28
        y = b[1] + 4
        d.rectangle((x, y, x + 24, y + 34), fill=(0, 0, 0))
        d.text((x + 3, y), str(n), fill=(255, 255, 0), font=font)
    return img, {name: n for n, (name, _) in enumerate(things, 1)}


def main():
    name = sys.argv[1]
    out_file = sys.argv[2] if len(sys.argv) > 2 else None
    power = subprocess.run("pmset -g batt | head -1; pmset -g | grep lowpowermode", shell=True,
                           capture_output=True, text=True).stdout.split("\n")
    print("model", name, "| power:", " ".join(" ".join(power).split()))
    model, proc = load(name)

    def ask(text, images, max_tokens, start="", stop=None):
        prompt = apply_chat_template(proc, model.config, text, num_images=len(images), enable_thinking=False) + start
        t0, first, text_out, last = time.perf_counter(), None, "", None
        for r in stream_generate(model, proc, prompt, image=images, max_tokens=max_tokens, temperature=0.0):
            first = first or time.perf_counter() - t0
            text_out += r.text
            last = r
            if stop and stop in text_out:
                break
        return dict(text=text_out.strip(), first=first, total=time.perf_counter() - t0, ptok=last.prompt_tokens,
                    gtok=last.generation_tokens, cached=last.cached_tokens, mem=last.peak_memory)

    frames = {k: Image.open("%s/%03d-color.jpg" % (REC, k)).convert("RGB") for k in PERSON}
    empty = Image.open(REC + "/072-color.jpg").convert("RGB")
    rows = []

    def add(task, size, k, ok, r):
        rows.append(dict(task=task, size="%dx%d" % size, frame=k, ok=ok, **r))

    BOX = 'Locate the person in dark trousers. Reply with JSON only: {"bbox_2d":[x1,y1,x2,y2]}'
    # Start the answer for the model so it only has to write the numbers.
    HEAD = dict(max_tokens=24, start='{"bbox_2d": [', stop="]")
    PICK = "Objects are marked with numbered yellow boxes. Which number marks %s? Reply with one digit only, or 0 if none."
    SAME = "Do both pictures show the same person's clothes and legs? Reply yes or no only."
    for size in SIZES:                                  # warm up every picture shape
        ask(BOX, [empty.resize(size)], 4)

    for size in SIZES:
        for k, img in frames.items():
            r = ask(BOX, [img.resize(size)], **HEAD)
            nums = [float(v) for v in re.findall(r"\d+(?:\.\d+)?", r["text"].replace("bbox_2d", ""))[:4]]
            box = [nums[0] * .64, nums[1] * .48, nums[2] * .64, nums[3] * .48] if len(nums) == 4 else None
            r["iou"] = round(iou(box, PERSON[k]), 2) if box and box[2] > box[0] and box[3] > box[1] else 0.0
            add("box", size, k, r["iou"] >= 0.5, r)
        for k, img in frames.items():
            pic, num = numbered(img, k)
            # alternate targets so "always the person" cannot score full marks
            who, words = [("person", "the person in dark trousers"), ("ball", "the pink ball"),
                          ("nobody", "the dog")][(k // 8) % 3]
            r = ask(PICK % words, [pic.resize(size)], 2)
            add("pick", size, k, r["text"][:1] == str(num.get(who, 0)), dict(r, want=who))
    crop = lambda k: frames[k].crop(PERSON[k]).resize((192, 384))
    door = lambda k: frames[k].crop((245, 60, 350, 270)).resize((192, 384))
    for k in list(PERSON)[1:]:
        r = ask(SAME, [crop(0), crop(k)], 2)
        add("same", (192, 384), k, r["text"].lower().startswith("yes"), r)
    r = ask(SAME, [crop(0), door(0)], 2)
    add("same", (192, 384), "door", r["text"].lower().startswith("no"), r)

    print("%-5s %-8s %3s %7s %7s %7s %6s %6s %6s  %s" % ("task", "size", "n", "median", "worst", "first", "in", "out", "/s", "right"))
    # Where the time before the first word goes
    for size in SIZES:
        prompt = apply_chat_template(proc, model.config, BOX, num_images=1, enable_thinking=False)
        prep, vis = [], []
        for img in list(frames.values())[:6]:
            t0 = time.perf_counter()
            x = prepare_inputs(proc, images=[img.resize(size)], prompts=prompt)
            mx.eval([v for v in x.values() if isinstance(v, mx.array)])
            t1 = time.perf_counter()
            emb = model.get_input_embeddings(x["input_ids"], x["pixel_values"],
                                             **{k: v for k, v in x.items() if k not in ("input_ids", "pixel_values", "attention_mask")})
            mx.eval(emb.inputs_embeds)
            prep.append(t1 - t0)
            vis.append(time.perf_counter() - t1)
        print("stages %dx%d: prepare picture %.0f ms, look at picture %.0f ms (rest = read the question, first word)"
              % (size + (st.median(prep) * 1e3, st.median(vis) * 1e3)))
    keys = list(dict.fromkeys((r["task"], r["size"]) for r in rows))
    for key in keys:
        g = [r for r in rows if (r["task"], r["size"]) == key]
        m = st.median(r["total"] for r in g)
        print("%-5s %-8s %3d %5.0fms %5.0fms %5.0fms %6d %6d %6.1f  %d/%d" % (
            key + (len(g), m * 1e3, max(r["total"] for r in g) * 1e3, st.median(r["first"] for r in g) * 1e3,
                   st.median(r["ptok"] for r in g), st.median(r["gtok"] for r in g), 1 / m, sum(r["ok"] for r in g), len(g))))
    print("cached prompt tokens: max %d; peak memory %.1f GB" % (max(r["cached"] for r in rows), max(r["mem"] for r in rows)))
    r = ask(BOX, [empty.resize(SIZES[0])], **HEAD)
    print("frame with (almost) nobody, box question ->", r["text"])
    print("wrong:", [(r["task"], r["size"], r["frame"], r.get("want", ""), r["text"][:60], r.get("iou", "")) for r in rows if not r["ok"]])
    if out_file:
        json.dump(rows, open(out_file, "w"), indent=1)


if __name__ == "__main__":
    main()
