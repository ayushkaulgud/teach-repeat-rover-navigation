# Presentation source

The deck is a published Claude Slides artifact, 16 slides, 16:9.

Live, editable, presentable:
https://claude.ai/artifact/Wy2tzMS7doSKFabrdNJyCr

The files here are an export of that artifact's source, version
`1796585558-4cc8`, taken 2026-12-06. They are the deck's content, not a
renderer, so opening `project/slides/*.html` in a browser shows unstyled
fragments. To present, download or edit the deck, use the link above. From
there it exports to PowerPoint (.pptx) and PDF.

## Layout

```
project/
  deck.json              slide order, section descriptions, fonts, title
  deck.css               the whole visual system: tokens, type scale,
                         table/card/figure/row components, light and dark
  slides/<id>.html       one file per slide, in deck.json's "order"
```

Each slide file holds its content plus an `<aside>` with the speaker note. The
notes carry the things that are easy to get wrong when presenting: which figure
is conditioned on what, where not to oversell, and which slide to lead with for
a sceptical audience.

## Slide order and what each one carries

| # | id | what it says | where the numbers come from |
| --- | --- | --- | --- |
| 1 | `cover` | Title, and a warning that four claims were withdrawn | - |
| 2 | `scenario` | The hazard, the 3 m horizon, the deciding fact 4.5 m out | - |
| 3 | `question` | How the question changed, four times | `TIMELINE.md` appendix B |
| 4 | `mechanism` | A stored manoeuvre does not steer, it breaks a tie | `crevice_planners.guide_cost` |
| 5 | `taxonomy` | Two of three hazard families need nothing | `autonomy_probe.csv`, `transfer_v2.csv` |
| 6 | `main` | The main comparison, nine arms | `transfer_branching.csv` |
| 7 | `causal` | Invert the demonstration and behaviour inverts | `ablation.csv` |
| 8 | `drift` | As localisation fails, guidance prevents collisions | `localisation_branching.csv` |
| 9 | `identity` | Transfer works by location, never by appearance | `retrieval.csv` |
| 10 | `substitution` | Stored knowledge and sensing range are substitutes | `retrieval.csv` |
| 11 | `orbital` | An orbital map closes 88% of the gap | `terrain_ladder.csv` |
| 12 | `keepout` | No cell size makes a keep-out map work | `terrain_quality.csv` |
| 13 | `ignorance` | A rover can know it needs help | `crevice_ignorance.py` |
| 14 | `rule` | When to spend a human, as four rules | all of the above |
| 15 | `withdrawn` | The four retracted claims | `WITHDRAWN.md` |
| 16 | `close` | The one-line claim, and the limitations | - |

## Corrections applied

Slide 15's footer said "62 regression tests" until 2026-12-06. The verified
count is **99**, and both this export and the published deck now say so.
`WITHDRAWN.md` section 5.1.
