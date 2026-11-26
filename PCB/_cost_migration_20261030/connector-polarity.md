# Connector polarity evidence — 2026-10-30

Read-only sourcing addendum. Only this analysis file was written; no native CAD, footprint, connector net or harness pin allocation was changed.

## Disposition

**The bounded search did not obtain a manufacturer drawing that unambiguously maps the positive contact to a PCB pad for the exact XT60PW-F and XT30PW-F/M variants. Keep their polarity-to-pad mapping on HOLD.** A library pad number, the old J4 footprint and third-party CAD are not independent maker polarity evidence.

| Part | Evidence inspected | What it establishes | Remaining gap |
|---|---|---|---|
| AMASS XT60PW-F | Saved `evidence/amass-catalog.pdf`, zero-based page 14 / printed page 15; existing `amass-catalog-14.png` | Exact PW male/female family, keyed physical outline and a polarity sign in the side projection | No explicit numbered electrical-contact-to-PCB-pad table or sufficiently resolved, independently checked projection-to-pad correspondence |
| AMASS XT30PW-M / XT30PW-F | Same saved catalog, zero-based page 7 / printed page 8, rendered in memory with Poppler | PW male/female families, keyed outlines, and separate 2 mm / 3 mm solder-leg suffixes | No verified electrical-contact-to-PCB-pad mapping; do not transfer F/M handedness by analogy |
| CONNFLY DS1013 IDC header | Exact-code search and official drawing URL below | A manufacturer-hosted DS1013 drawing location was identified | Maker PDF retrieval failed; no inspected maker pin-1 triangle/contact-number view. Exact selected contact count and full suffix must be matched before using any drawing |

AMASS does not need to assign KiCad's pad numbers. A project may define its own numbering once the **physical positive contact and corresponding solder tail** are proven in a named view. That physical correlation has not been closed here. Top view, mating-face view and solder-side view must not be interchanged.

## Official AMASS sources and next targeted check

The [official XT60PW product page](https://www.china-amass.com/biao/289.html) identifies XT60PW-F/M and exposes four drawing images. These are useful leads beyond the older V1.2 sheet, but their image contents were **not successfully retrieved or visually inspected in this task**:

- [Drawing image 1](https://www.china-amass.com/ueditor/php/upload/image/20241114/1731552496741780.png)
- [Drawing image 2](https://www.china-amass.com/ueditor/php/upload/image/20241114/1731552518247979.png)
- [Drawing image 3](https://www.china-amass.com/ueditor/php/upload/image/20241114/1731552539203097.png)
- [Drawing image 4](https://www.china-amass.com/ueditor/php/upload/image/20241114/1731552551111812.png)

Web tools indexed the image URLs but returned no readable image. A local read-only Python download failed with DNS error `getaddrinfo failed`. The coordinator has these four URLs for its existing evidence-fetch path. Do not describe the links themselves as inspected polarity proof.

Official catalog leads: [2024 AMASS catalog](https://www.china-amass.com/public/upload/20240724/f0e2b366ec22371aad62b2d6948772a0.pdf), [2026 AMASS catalog](https://www.china-amass.com/public/upload/20260207/7fa24f5a6f35ec66c7a115c07a34ab06.pdf). Web search extracts locate the XT30PW and XT60PW family pages, but full remote PDF retrieval timed out. The saved local catalog, rather than a search extract, was used for visual observations above. No current rating or interchangeable revision is inferred from these mixed catalog/drawing generations.

The smallest useful next check is to inspect the four official PNGs and record the exact variant/revision, viewing direction, housing key, positive-contact location and corresponding solder-tail location on one annotated maker view. Until that succeeds, do not resolve a mirrored F/M mapping from intuition or a stock footprint.

## CONNFLY DS1013 pin 1

The manufacturer drawing link found was [CONNFLY DS1013.pdf](https://www.connfly.com/userfiles/image/UpLoadFile/File/2014/10/29/DS1013.pdf). Both HTTP and HTTPS retrieval failed in the web tool. Distributor searches surfaced DS1013-20SSIB1 and DS1013-20SSIB1-B-0, but those search labels do not prove that either is the current selected exact ordering code. An SMT-family drawing also appeared; it was rejected as evidence for the straight THT part.

Accordingly, **no maker-derived pin-1 physical marking or footprint orientation is asserted**. Match the selected 20/40-position part's complete code and vertical/right-angle variant, then inspect the manufacturer's mating-face/top-view pin numbers and molded triangle relative to the key slot. A generic IDC convention or a third-party rectangular pad is insufficient evidence of the selected manufacturer's orientation.

## Checks and limits

- Visually inspected the existing AMASS printed page 15 image and rendered printed page 8 directly from the saved PDF in memory; no new image files were written.
- Ran `git status --short --untracked-files=all`; the workspace contains extensive existing/shared changes, which were preserved.
- Ran `python agent_harness/software/validate_context_memory.py`: **FAIL**, reporting changed source snapshots, including the electrical skill/role and current PCB files. Refreshed the current electrical role/skill and consulted the current connector-plan polarity/interface notes. No snapshot hashes or context files were changed.
- No native CAD changes, manufacturing release, sample continuity check or hardware action occurred. The result is a sourcing HOLD with exact official retrieval leads, not a completed polarity qualification.
