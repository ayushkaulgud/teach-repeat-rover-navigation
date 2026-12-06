# Demo video narration

`demo.mp4` is 60.2 seconds, 1280x720, 24 fps, silent. The script below is timed
to the cuts. Total is about 150 words, which lands at a normal speaking pace of
roughly 150 words per minute. Do not rush to fit. If you run long anywhere, say
so and I will stretch that scene and re-render.

Tone notes: short sentences, no filler at the start, and land the number in
each scene. The video already shows what is happening, so the narration should
say what it means.

---

### 0:00 to 0:04 — title

> A rover meets a crevice its autonomy cannot handle. A human drives it through
> once. Should it store that?

*(~20 words, 4 seconds. Start speaking immediately, on the title fade-in.)*

---

### 0:04 to 0:11 — the hazard

> Here is the hazard. Two ways through, and one of them is a dead end. You can
> see that from up here. The rover sees three metres.

*(~26 words, 7 seconds. Pause briefly before "The rover sees three metres" so it
lands on the red label appearing.)*

---

### 0:11 to 0:22 — the drive

> Same world, same sensor, two runs. The left rover has nothing stored. The
> right one was told which way through, by a single waypoint. Watch the
> distance.

*(~27 words, 11 seconds. Leave the last three seconds silent and let the two
distance counters finish. 33.2 metres against 13.6.)*

---

### 0:22 to 0:31 — why range does not fix it

> This is the moment it commits. Four percent of the far side is known, and not
> one cell of the roof that makes the left opening a dead end. A longer sensor
> does not fix this. It only makes being wrong cheaper.

*(~44 words, 9 seconds. This is the densest line in the script. If it feels
tight, cut "and not one cell of the roof that makes the left opening a dead
end" down to "and none of the roof".)*

---

### 0:31 to 0:41 — the ceiling

> So retrieve the right manoeuvre by matching the hazard. You cannot. These two
> worlds are identical in every cell the rover can sense, and the answer is on
> opposite sides. Fifty percent is a ceiling, not a result.

*(~40 words, 10 seconds.)*

---

### 0:41 to 0:50 — the orbital map

> A human is not the only source of that missing bit. An orbital map wrong
> about half the ground closes eighty-eight percent of the gap. That argues
> against the thing I set out to build.

*(~36 words, 9 seconds. Say the last sentence flatly. It is the strongest thing
in the talk and it does not need selling.)*

---

### 0:50 to 1:00 — the rule

> So the claim is narrow. Store a manoeuvre only where the deciding fact is
> hidden from the rover and nobody cheaper has it. Let autonomy run when a
> wrong guess costs distance. Call a human when it cannot be undone.

*(~42 words, 10 seconds. The four rules fade in one at a time. End on the last
one, then let the final three seconds run silent.)*

---

## Recording and muxing

Record as a single take if you can, in a quiet room, phone or laptop mic is
fine. Export as `narration.m4a` or `narration.wav`.

To attach it yourself in any editor, drop `demo.mp4` on the timeline and lay the
audio under it.

To have me do it, send me the audio file and I will mux it losslessly:

```
ffmpeg -i demo.mp4 -i narration.m4a -c:v copy -c:a aac -b:a 192k \
       -shortest demo_narrated.mp4
```

I can also nudge any scene longer or shorter first if a line does not fit.

## Hosting

The report needs an accessible link at the end of the abstract. YouTube unlisted
or a Google Drive link set to "anyone with the link can view" both work. Send me
the URL and I will drop it into the paper and rebuild the PDF. The placeholder
in the abstract is currently the literal text `VIDEO_LINK_HERE`.
