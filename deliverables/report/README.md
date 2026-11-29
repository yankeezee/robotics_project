# Checked report and supplementary diagnostics

`main.tex` and `main.pdf` are corrected copies of the supplied report. `partner_original.tex` and `partner_original.pdf` preserve the partner inputs. The originals are not submission copies.

Compile from this directory with `pdflatex -interaction=nonstopmode -halt-on-error main.tex` twice. All three figures are bundled in `figures/`; no network downloads are needed for compilation.

From the repository root, reproduce the supplementary analysis with:

```powershell
python deliverables/report/analysis/analyze_logs.py
```

The script uses Python's standard library only, verifies the original `raw_logs.zip` checksum, and writes four CSV tables plus `diagnostics.json` beside itself. It reads the frozen archive rather than current planner code. It never rewrites the primary experiment.

## Changes supported by the evidence

- Collision evaluation uses relative-motion swept line segments between 64 ms sampled states, not endpoint-only checking. It is geometric overlap, not observed physical contact.
- Planning uses an extra shared 0.10 m pedestrian-model buffer in addition to the 0.20 m rejection margin. Outcome metrics use unbuffered geometric gaps.
- Mode proportions exclude the final outcome row, because it has no executed control interval. This yields 76.4%/76.4% speed-limited steps for crossing, 25.9%/26.1% for oncoming, and 86.0%/86.0% for stop/turn (reactive/predictive). The original report's 76.3%,25.8%,85.9% values used a slightly different denominator; this is a reporting-definition correction, not a changed experiment.
- First braking *command mode* in oncoming seed6008 is 8.640 s reactive versus 7.296 s predictive. This is not the instant of zero measured speed. Lateral positions at those respective times differ by 0.0488 m.
- Post hoc velocity-estimator response within 0.01 m/s of the new scripted velocity has a median delay of 0.220 s after stopping and 0.211 s after turning, over 20 predictive stop/turn cases. These are descriptive diagnostics, not a new prospective hypothesis test.
- Similarity under the shared controller supports a possible mechanism, not a causal estimate. Python and Webots configurations differ in several dimensions, so physics versus controller design was not isolated.
- Negative differences favour prediction for travel time, path and waiting. Positive minimum-clearance differences mean a larger gap for prediction. The paired-difference figure displays only the first three quantities.
- The frozen revision's 45 tests include its nine Webots package tests; the counts are not additive. Later multi-pedestrian tests do not retroactively change this count.

## Remaining author review

The supplied contribution paragraph attributes the reactive baseline to Sophia, while the same report says the reactive guidance layers were part of Anastasiia's baseline and the repository assigns Webots/reactive navigation to Anastasiia. The paragraph is preserved to avoid inventing authorship. Both authors should agree on its wording before submission. A statement that both authors reviewed the final contents also remains an author responsibility.

The report's primary evidence remains the original 120 one-pedestrian runs. New multi-pedestrian development trials and the video belong to separate supplements; they must not be pooled into that sample. No additional causal ablation is claimed.
