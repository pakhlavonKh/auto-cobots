# Perception evaluation (match 1.0 m, range 8.0 m)

| Run | Stream | Frames | GT | MOTA | MOTP [m] | IDF1 | Recall | Precision | IDSW | Frag | MT | ML |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| crossing_person | classified_persons | 397 | 300 | 0.757 | 0.072 | 0.143 | 0.820 | 0.950 | 6 | 6 | 1/1 | 0/1 |
| crossing_person | tracked_persons | 397 | 300 | 0.757 | 0.072 | 0.143 | 0.820 | 0.950 | 6 | 6 | 1/1 | 0/1 |
| dynamic_warehouse | classified_persons | 347 | 690 | 0.858 | 0.066 | 0.592 | 0.914 | 0.960 | 13 | 10 | 3/3 | 0/3 |
| dynamic_warehouse | tracked_persons | 347 | 690 | 0.858 | 0.066 | 0.592 | 0.914 | 0.960 | 13 | 10 | 3/3 | 0/3 |
| person_dataset | classified_persons | 338 | 1278 | 0.867 | 0.089 | 0.666 | 0.977 | 0.909 | 16 | 2 | 5/5 | 0/5 |
| person_dataset | tracked_persons | 338 | 1278 | 0.867 | 0.089 | 0.666 | 0.977 | 0.909 | 16 | 2 | 5/5 | 0/5 |

## Roles (on matched tracks)

| Run | Stream | Matches | Coverage | Accuracy | Balanced acc. | worker acc. | visitor acc. | child acc. | child→adult |
|---|---|---|---|---|---|---|---|---|---|
| crossing_person | classified_persons | 246 | 0.041 | 0.000 | 0.000 | 0.000 | n/a | n/a | 0 |
| crossing_person | tracked_persons | 246 | 0.000 | n/a | n/a | n/a | n/a | n/a | 0 |
| dynamic_warehouse | classified_persons | 631 | 0.010 | 0.000 | 0.000 | 0.000 | n/a | n/a | 0 |
| dynamic_warehouse | tracked_persons | 631 | 0.000 | n/a | n/a | n/a | n/a | n/a | 0 |
| person_dataset | classified_persons | 1249 | 0.014 | 0.647 | 0.500 | 0.000 | 1.000 | n/a | 0 |
| person_dataset | tracked_persons | 1249 | 0.000 | n/a | n/a | n/a | n/a | n/a | 0 |

Coverage = share of matched tracks with a role other than UNKNOWN; accuracy is over those. child→adult = matches where a child was labelled worker or visitor.
