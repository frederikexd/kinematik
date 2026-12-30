# Air-side heat transfer of a measured plate-fin surface (an open check, not a blind test)

Surface 46.45T of Kays and London, *Compact Heat Exchangers*: 46.45 fins per inch, 2.54 mm between the plates,
0.0508 mm fins, 66.8 mm long, hydraulic diameter 0.805 mm. The measured Colburn j values are the "experimental" column
of Table 2 in Chemical Engineering Transactions 88 (2021), doi 10.3303/CET2188086, whose table calls the surface 46.95T
and its figure 46.45T. Its first row (Re 300) could not be read reliably and is left out.

`radiator_geometry.nu_air` gives every one of the 12 points within 20 %. The laminar film alone, used before, gave 3 of
12 and was 73 % low at Re 10,000. The turbulent part is Gnielinski's correlation as published; nothing was fitted here.

**The measurement was seen before the change, so this shows the change works on this surface, not that it predicts.**
The surface is listed as triangular, yet its measured heat transfer and friction follow a rectangular passage. A sharp
triangle would read about half the measured heat transfer, so KinematiK has no triangle correction.
