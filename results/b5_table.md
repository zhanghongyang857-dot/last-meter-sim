# Recognition results (simulation)

Robot placed by the referee at the stop pose or with an offset; 7-frame vote, accept at 4 agreeing frames, give up after 30 frames. Per offset: 2 task cards and the item at each of the 3 stations. Lateral offset + = robot shifted to its left; yaw + = robot turned to its left (so +side with -yaw keeps the tag near the image centre, +side with +yaw pushes it out of view).

| Target | Offset | Runs | Fully correct | Code correct | Mean frames to decide |
|---|---|---|---|---|---|
| card | side 0 cm, yaw -20° | 2 | 0/2 | 0/2 | 30.0 |
| card | side 0 cm, yaw +0° | 2 | 2/2 | 2/2 | 4.0 |
| card | side 0 cm, yaw +20° | 2 | 0/2 | 0/2 | 30.0 |
| card | side 15 cm, yaw -20° | 2 | 0/2 | 0/2 | 30.0 |
| card | side 15 cm, yaw +0° | 2 | 2/2 | 2/2 | 4.0 |
| card | side 15 cm, yaw +20° | 2 | 0/2 | 0/2 | 30.0 |
| card | side 30 cm, yaw -20° | 2 | 2/2 | 2/2 | 4.0 |
| card | side 30 cm, yaw +0° | 2 | 0/2 | 0/2 | 30.0 |
| card | side 30 cm, yaw +20° | 2 | 0/2 | 0/2 | 30.0 |
| card | 0.4 m further | 2 | 2/2 | 2/2 | 4.0 |
| item | side 0 cm, yaw -20° | 3 | 0/3 | 0/3 | 30.0 |
| item | side 0 cm, yaw +0° | 3 | 3/3 | 3/3 | 4.0 |
| item | side 0 cm, yaw +20° | 3 | 0/3 | 0/3 | 30.0 |
| item | side 15 cm, yaw -20° | 3 | 3/3 | 3/3 | 4.0 |
| item | side 15 cm, yaw +0° | 3 | 3/3 | 3/3 | 4.0 |
| item | side 15 cm, yaw +20° | 3 | 0/3 | 0/3 | 30.0 |
| item | side 30 cm, yaw -20° | 3 | 3/3 | 3/3 | 4.0 |
| item | side 30 cm, yaw +0° | 3 | 0/3 | 0/3 | 30.0 |
| item | side 30 cm, yaw +20° | 3 | 0/3 | 0/3 | 30.0 |
| item | 0.4 m further | 3 | 3/3 | 3/3 | 4.0 |

Failures: card1_o0 (got None, expected [0, 1]), card1_o2 (got None, expected [0, 1]), card1_o3 (got None, expected [0, 1]), card1_o5 (got None, expected [0, 1]), card1_o7 (got None, expected [0, 1]), card1_o8 (got None, expected [0, 1]), card4_o0 (got None, expected [2, 0]), card4_o2 (got None, expected [2, 0]), card4_o3 (got None, expected [2, 0]), card4_o5 (got None, expected [2, 0]), card4_o7 (got None, expected [2, 0]), card4_o8 (got None, expected [2, 0]), item_p0_s0_o0 (got None, expected [10, 'red']), item_p0_s0_o2 (got None, expected [10, 'red']), item_p0_s0_o5 (got None, expected [10, 'red']), item_p0_s0_o7 (got None, expected [10, 'red']), item_p0_s0_o8 (got None, expected [10, 'red']), item_p0_s1_o0 (got None, expected [11, 'green']), item_p0_s1_o2 (got None, expected [11, 'green']), item_p0_s1_o5 (got None, expected [11, 'green']), item_p0_s1_o7 (got None, expected [11, 'green']), item_p0_s1_o8 (got None, expected [11, 'green']), item_p0_s2_o0 (got None, expected [12, 'blue']), item_p0_s2_o2 (got None, expected [12, 'blue']), item_p0_s2_o5 (got None, expected [12, 'blue']), item_p0_s2_o7 (got None, expected [12, 'blue']), item_p0_s2_o8 (got None, expected [12, 'blue'])

## Reading the results

- Every target was read correctly whenever the whole tag (with its white border) was in the image: never a wrong code or colour, only "no decision" when the tag was cut off.
- At the stop pose the camera is only ~0.45 m from the item tag (0.56 m from the card), so the tag fills a large part of the 60° image. A heading error of 20° is enough to push its border out of the frame (see b5_clipped_tag_yaw20.png); a lateral offset is tolerated when the heading points back at the tag.
- From 0.4 m further back the tag is read in every case. Design consequence for the mission: read the card and the item on the approach, about 0.9 m away, and if no decision is reached, rotate on the spot towards the known station position and look again.

## Limits

Simulated lighting is uniform and the tags are rendered without blur, glare or print defects, so this only shows the pipeline works and how far off the stop pose may be. Real-camera accuracy is measured separately in apriltag_test/.
