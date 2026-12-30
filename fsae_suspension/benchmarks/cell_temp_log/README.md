# Practice: cell temperature from the first part of a log

Open practice, not a blind test. `scripts/cell_temp_log_practice.py` runs `suspension/cell_temp_log.py` on 46 lab drives of one
Panasonic 18650PF cell: it fits 20 minutes and predicts the next 20. Data: P. Kollmeyer, Panasonic 18650PF Li-ion Battery Data,
Mendeley Data, doi 10.17632/wykht8y7tg.1, CC BY 4.0. The data is not copied here. The method's range and its use of the middle of
all good fits were chosen on these drives, so the table shows how it was tuned, not how it does on new data.

With temperatures rounded to 1 °C, as in many battery logs:

| Chamber, and load after the first part compared with before | Cases | Highest temperature, median and worst error | Always inside the range |
|---|---|---|---|
| 10 °C or warmer, 0.5 to 2 times | 16 | 0.7 °C, 3.7 °C | 16 of 16 |
| 10 °C or warmer, any other load | 18 | 0.4 °C, 13.6 °C | 15 of 18 |
| 0 °C or colder | 105 | 0.9 °C, 91 °C | 69 of 105 |

So the app warns outside the first row. Cold cells lose much of their resistance as they warm up, which the method does not know.
The cases overlap in time and come from one cell, so they are fewer independent checks than they look. The last 15 % of each
drive, a nearly empty cell, is left out, so the method is not tested there.
