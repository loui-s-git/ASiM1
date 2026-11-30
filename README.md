# Franka Dashboard V18

As of 2026-11-30 · applies to `Franka_Dashboard_V18.py`, `Franka_Robot_V18.py`, `drive_model.joblib` and `waypoints.json`

## Terminal commands on the Linux PC

All commands run in a terminal on the robot PC (Ubuntu). Put `Franka_Dashboard_V18.py`, `Franka_Robot_V18.py`, `drive_model.joblib`, `train_drive_model.py` and `drive_dimensions.csv` together in one folder, here `~/Downloads`. Only `Franka_Dashboard_V18.py` is started; it loads `Franka_Robot_V18.py` and the model itself.

Always start the dashboard from this folder. `waypoints.json`, `dashboard_settings.json` and the `logs/` folder are relative to the current folder.

Before starting: unlock the robot in Desk and activate FCI.

### One-time setup

```bash
source ~/franka_venv/bin/activate      # venv from install_franka.sh (numpy, panda-python)
cd ~/Downloads
pip install -r requirements.txt        # nicegui, scikit-learn, scipy, pandas: not installed by install_franka.sh
```

### Start the dashboard

```bash
source ~/franka_venv/bin/activate
cd ~/Downloads
python3 Franka_Dashboard_V18.py                # opens http://localhost:8080 in the browser
```

- Worker view: http://localhost:8080/?view=worker. After each part the worker confirms with "Correct" or "Wrong" whether the decision was right. With "Wrong" they pick the actual part. The input ends up as "Actual" in the confusion matrix, the CSV and the summary.
- Set the robot IP in the dashboard under "Connection" (default 172.16.0.2); it is saved. The waypoints file is under "Data & files".
- After the bench test the dashboard decides at random whether a part is defective: defective → reject container, otherwise into its SSD or HDD container. Set the probability under "Testing bench" → "Defect rate" (default 50 %, 0 % turns it off).
- Quit with Ctrl+C in the terminal.

### Train the classification model

The model learns from `drive_dimensions.csv` which combination of thickness (finger opening) and weight belongs to an SSD, HDD 2.5″ or HDD 3.5″. pandas reads the CSV (`read_csv`); training uses scikit-learn: 75/25 train/test split, logistic regression, C chosen by cross-validation on the training part. The script prints the test accuracy and the confusion matrix and saves the fitted sklearn pipeline as `drive_model.joblib`. The dashboard loads it and computes with `predict_proba`.

Train on the robot PC in the same venv as the dashboard. The saved pipeline only loads reliably with the same scikit-learn version, which is why that version is pinned in `requirements.txt`. So retrain once after `pip install -r requirements.txt`.

```bash
source ~/franka_venv/bin/activate
cd ~/Downloads
python3 train_drive_model.py                   # drive_dimensions.csv → drive_model.joblib
```

Restart the dashboard after training; it loads `drive_model.joblib` only at start.

## Teach-in procedure

17 paths, each with at least 5 waypoints. Keep the order: every path has to start where the previous one ends. You can tick the boxes while teaching.

## Overview

Under "Classification" the switches "Sort SSD", "Sort HDD 2.5″" and "Sort HDD 3.5″" select which drive types are sorted. Every selected type needs all of its paths taught, otherwise no cycle starts. Parts of an unselected type are put back into the holder after weighing.

| # | Path | Starts at | Ends at | Needed |
|---|---|---|---|---|
| 1 | `to_holder` | start point | grasp pose at the holder | yes |
| 2 | `to_weigh` | pose after the lift | weigh spot | yes |
| 3 | `start_to_weigh` | start point | weigh spot | optional, recommended |
| 4 | `to_bench25` | weigh spot | approach pose above the 2.5″ bench | for SSD or HDD 2.5″ |
| 5 | `out_bench25` | seat in the 2.5″ bench | neutral pose next to the benches | for SSD or HDD 2.5″ |
| 6 | `to_ssd` | end of `out_bench25` | drop pose over the SSD container | for SSD |
| 7 | `home_ssd` | drop pose over the SSD container | start point | for SSD |
| 8 | `to_hdd25` | end of `out_bench25` | drop pose over the HDD 2.5″ container | for HDD 2.5″ |
| 9 | `home_hdd25` | drop pose over the HDD 2.5″ container | start point | for HDD 2.5″ |
| 10 | `to_bench35` | weigh spot | approach pose above the 3.5″ bench | for HDD 3.5″ |
| 11 | `out_bench35` | seat in the 3.5″ bench | neutral pose next to the benches | for HDD 3.5″ |
| 12 | `to_hdd35` | end of `out_bench35` | drop pose over the HDD 3.5″ container | for HDD 3.5″ |
| 13 | `home_hdd35` | drop pose over the HDD 3.5″ container | start point | for HDD 3.5″ |
| 14 | `to_reject` | weigh spot | drop pose over the reject container | only with reject |
| 15 | `home_reject` | drop pose over the reject container | start point | with `to_reject` or defect rate > 0 |
| 16 | `to_reject25` | end of `out_bench25` | drop pose over the reject container | for SSD / HDD 2.5″ with defect rate > 0 |
| 17 | `to_reject35` | end of `out_bench35` | drop pose over the reject container | for HDD 3.5″ with defect rate > 0 |

## Preparation and basic rules

- [ ] **Set the lift height first.** Set "Lift height" in the Motion section, for example to 50 mm. Do not change it afterwards, otherwise `to_holder` and `to_weigh` no longer fit together.
- [ ] **Start slowly.** Set the "Speed factor" to 0.1 for the first test drives.
- [ ] **Calibrate the gripper** with "Home gripper".
- [ ] **Have drives ready:** one SSD, one HDD 2.5″ and one HDD 3.5″.

Rules for every path:

- **Every path starts with the drive button.** Click the path in the list and press "Drive to end of previous path". Then press W right away, without moving the arm. If the arm already stands at the end of the previous path, the button does not move.
- **Open the gripper before every drive** with "Open gripper". The drive usually passes the grasp pose at the holder, where a closed gripper would hit a drive.
- **Never move vertical sections by hand.** Use the Straight buttons with 10 mm and 2 mm for them. They keep x, y and the rotation exact.
- **The arm does not move in a straight line between two points.** So place points close together near the holder, the benches and the containers. In free space larger gaps are fine.
- **Do not flip the joint configuration.** Keep the elbow up and turn the wrist only a little between two points. No joint in Telemetry should turn yellow.
- **The arm has to move between two W presses.** Otherwise the dashboard discards the point.
- **Fix a path instead of teaching it again:** click the path and press "Edit stored path". The stored points then appear in the draft, each with four buttons: "Drive to this waypoint" drives the arm there along the draft's points, starting at the nearest one; "Replace" sets the point to the current pose; "Insert" adds the current pose after it; "Remove" deletes it. Then "Save path". To drive to a point the arm has to stand at the path already, otherwise use "Drive to end of previous path" first.
- **Read the log after every save.** There must be no "Gap after saving" message.
- **Teach with a real drive where clearances matter.** Hold the drive between the fingers and press "Test grasp". The gripper then closes without the arm moving.
- **A 3.5″ HDD pulls the arm down a little in teaching mode,** because its weight is not compensated. Support the arm by hand then.
- On the first save of a session the dashboard creates `waypoints.json.bak` automatically.

## 1. `to_holder`: from the start point to the grasp pose

Put a drive into the holder and open the gripper.

- [ ] **P1 start point:** free above the table, gripper pointing down. All ways back end here. To keep the old start point, drive "Go to start" first and press W there.
- [ ] **P2 intermediate point** in free space towards the holder.
- [ ] **P3 intermediate point** 10 to 15 cm above the holder, gripper already aligned.
- [ ] **P4 exactly above the grasp pose, at lift height:** guide the open gripper by hand into the grasp pose and do not press W yet. Then move up by the lift height with the Straight buttons, for 50 mm five times 10 mm. Only then W.
- [ ] **P5 grasp pose:** move the same distance back down with the Straight buttons and press W.
- [ ] **Save.**

P4 is also the way back after an empty grasp and after putting a part back. That is why it has to be exactly above the grasp pose.

## 2. `to_weigh`: from the pose after the lift to the weigh spot

The drive button drives `to_holder`, lifts and stops exactly at P1.

- [ ] **P1 pose after the lift:** W right away.
- [ ] **P2 further up:** move up with the Straight buttons until a drive would be completely out of the holder with 2 cm to spare. W.
- [ ] **P3 intermediate point** towards the weigh spot.
- [ ] **P4 intermediate point** just before the weigh spot.
- [ ] **P5 weigh spot:** free in the air, nothing touches the hand or cables. Every part is tared and weighed here. W.
- [ ] **Save.**

## 3. `start_to_weigh`: empty from the start point to the weigh spot

Optional, but recommended. Without this path the empty arm jumps straight from the start point across the holder. The drive button drives to the start point.

- [ ] **P1 start point:** W right away.
- [ ] **P2 intermediate point** on a way that avoids the holder.
- [ ] **P3 intermediate point.**
- [ ] **P4 intermediate point** close to the weigh spot.
- [ ] **P5 weigh spot:** press "Finish at the weigh spot". This appends the exact weigh spot as the last point.
- [ ] **Save.**

## 4. `to_bench25`: from the weigh spot to the approach pose above the 2.5″ bench

After the drive button the arm stands at the weigh spot. Take an SSD into the gripper there with "Test grasp".

- [ ] **P1 weigh spot:** W right away.
- [ ] **P2 intermediate point** towards the bench.
- [ ] **P3 intermediate point** keeping clear of the 3.5″ bench. The two benches are only 68 mm apart.
- [ ] **P4 intermediate point** 10 to 15 cm above the bench, gripper already turned as for inserting.
- [ ] **P5 approach pose:** guide the SSD by hand into the slot until it sits, and do not press W yet. Then move up with the Straight buttons until the lower edge of the SSD is 2 to 5 cm above the bench. **Count the steps.** W.
- [ ] **Save** and do not move the arm any more.

## 5. `out_bench25`: from the seat in the 2.5″ bench to clear above it

If the bench cannot be reached straight from above, the path may also start at the top and only then move into the bench. The lowest point then counts as the seat, the points before it are the way in. The point right before the seat has to be straight above it, because from there the arm lowers the part force-guarded and re-grasps at the bottom.

Directly afterwards; the arm still stands at the approach pose and holds the SSD.

- [ ] **P1 seat:** move back down exactly the same steps with the Straight buttons, the last ones with 2 mm. The SSD then sits fully in the bench again. W.
- [ ] **P2:** 10 mm up. W.
- [ ] **P3:** further up until the SSD is completely out of the bench with 2 cm to spare. W.
- [ ] **P4:** away from the bench towards the containers, at a safe height. W.
- [ ] **P5 neutral pose,** clear of both benches. `to_ssd` and `to_hdd25` start here. W.
- [ ] **Save.**

## 6. `to_ssd`: from the end of `out_bench25` to above the SSD container

Directly afterwards; the SSD is still in the gripper.

- [ ] **P1 end of `out_bench25`:** W right away.
- [ ] **P2 intermediate point** around obstacles.
- [ ] **P3 intermediate point** around obstacles.
- [ ] **P4:** 10 to 15 cm above the SSD container.
- [ ] **P5 drop pose:** centred above the container, the lower edge of the SSD a few centimetres above the rim. W.
- [ ] **Save.** Then press "Open gripper" so the SSD falls into the container.

## 7. `home_ssd`: from the SSD container back to the start point

Directly afterwards.

- [ ] **P1 drop pose:** W right away.
- [ ] **P2:** straight up out of the container with the Straight buttons. W.
- [ ] **P3 intermediate point** around obstacles.
- [ ] **P4 intermediate point** close to the start point.
- [ ] **P5 start point:** press "Finish at the start point". This appends the exact start point.
- [ ] **Save.**

If you leave out P5, the program still appends the start point, but it then drives an untaught jump, up to 1.67 rad in the last log.

## 8. `to_hdd25`: from the end of `out_bench25` to above the HDD 2.5″ container

The drive button drives the whole chain to the end of `out_bench25`. Take an HDD 2.5″ into the gripper there with "Test grasp".

- [ ] **P1 end of `out_bench25`:** W right away.
- [ ] **P2 intermediate point** around obstacles.
- [ ] **P3 intermediate point** around obstacles.
- [ ] **P4:** 10 to 15 cm above the HDD 2.5″ container.
- [ ] **P5 drop pose:** centred above the container, the lower edge of the HDD a few centimetres above the rim. W.
- [ ] **Save.** Then press "Open gripper".

## 9. `home_hdd25`: from the HDD 2.5″ container back to the start point

Directly afterwards.

- [ ] **P1 drop pose:** W right away.
- [ ] **P2:** straight up out of the container with the Straight buttons. W.
- [ ] **P3 intermediate point** around obstacles.
- [ ] **P4 intermediate point** close to the start point.
- [ ] **P5 start point:** press "Finish at the start point".
- [ ] **Save.**

## 10. `to_bench35`: from the weigh spot to the approach pose above the 3.5″ bench

Paths 10 to 13 are only needed when "Sort HDD 3.5″" is switched on.

After the drive button the arm stands at the weigh spot. Take an HDD 3.5″ into the gripper there with "Test grasp" and support the arm.

- [ ] **P1 weigh spot:** W right away.
- [ ] **P2 intermediate point** towards the bench.
- [ ] **P3 intermediate point** keeping clear of the 2.5″ bench.
- [ ] **P4 intermediate point** 10 to 15 cm above the bench, gripper already turned as for inserting.
- [ ] **P5 approach pose:** guide the HDD by hand into the slot until it sits, and do not press W yet. Then move up with the Straight buttons until the lower edge is 2 to 5 cm above the bench. **Count the steps.** W.
- [ ] **Save** and do not move the arm any more.

## 11. `out_bench35`: from the seat in the 3.5″ bench to clear above it

If the bench cannot be reached straight from above, the path may also start at the top and only then move into the bench. The lowest point then counts as the seat, the points before it are the way in. The point right before the seat has to be straight above it, because from there the arm lowers the part force-guarded and re-grasps at the bottom.

Directly afterwards; the arm still stands at the approach pose and holds the HDD.

- [ ] **P1 seat:** move back down exactly the same steps with the Straight buttons, the last ones with 2 mm. W.
- [ ] **P2:** 10 mm up. W.
- [ ] **P3:** further up until the HDD is completely out of the bench with 2 cm to spare. W.
- [ ] **P4:** away from the bench towards the containers, at a safe height. W.
- [ ] **P5 neutral pose,** clear of both benches. `to_hdd35` starts here. W.
- [ ] **Save.**

## 12. `to_hdd35`: from the end of `out_bench35` to above the HDD 3.5″ container

Directly afterwards; the HDD is still in the gripper.

- [ ] **P1 end of `out_bench35`:** W right away.
- [ ] **P2 intermediate point** around obstacles.
- [ ] **P3 intermediate point** around obstacles.
- [ ] **P4:** 10 to 15 cm above the HDD 3.5″ container.
- [ ] **P5 drop pose:** centred above the container, the lower edge of the HDD a few centimetres above the rim. W.
- [ ] **Save.** Then press "Open gripper".

## 13. `home_hdd35`: from the HDD 3.5″ container back to the start point

Directly afterwards.

- [ ] **P1 drop pose:** W right away.
- [ ] **P2:** straight up out of the container with the Straight buttons. W.
- [ ] **P3 intermediate point** around obstacles.
- [ ] **P4 intermediate point** close to the start point.
- [ ] **P5 start point:** press "Finish at the start point".
- [ ] **Save.**

## 14. `to_reject`: from the weigh spot to above the reject container

Only needed when "Reject implausible parts" is on. Rejects do not go via the bench. After the drive button the arm stands at the weigh spot. Take any drive into the gripper there with "Test grasp".

- [ ] **P1 weigh spot:** W right away.
- [ ] **P2 intermediate point** around obstacles.
- [ ] **P3 intermediate point** around obstacles.
- [ ] **P4:** 10 to 15 cm above the reject container.
- [ ] **P5 drop pose:** centred above the container, the lower edge of the drive a few centimetres above the rim. W.
- [ ] **Save.** Then press "Open gripper".

## 15. `home_reject`: from the reject container back to the start point

Required as soon as `to_reject` is taught or the defect rate is above 0. Directly afterwards. Without `to_reject`, teach 16 (`to_reject25`) first and then this path; the drive button then goes via the 2.5″ bench to the reject container.

- [ ] **P1 drop pose:** W right away.
- [ ] **P2:** straight up out of the container with the Straight buttons. W.
- [ ] **P3 intermediate point** around obstacles.
- [ ] **P4 intermediate point** close to the start point.
- [ ] **P5 start point:** press "Finish at the start point".
- [ ] **Save.**

## 16. `to_reject25`: from the 2.5″ bench exit to the reject container

Needed when the defect rate under "Testing bench" is above 0 (default 50 %). After the bench test the dashboard decides at random whether the part is defective. Defective SSDs and HDDs 2.5″ go along this path into the reject container and back via `home_reject`. The drive button drives the chain to the end of `out_bench25`. Take an SSD into the gripper there with "Test grasp".

- [ ] **P1 end of `out_bench25`:** W right away.
- [ ] **P2 intermediate point** around obstacles.
- [ ] **P3 intermediate point** around obstacles.
- [ ] **P4:** 10 to 15 cm above the reject container.
- [ ] **P5 drop pose:** press "Finish at the end of to_reject". The path then ends exactly where `home_reject` starts. Without `to_reject`, set the drop pose yourself: centred above the container, the lower edge of the drive a few centimetres above the rim. W.
- [ ] **Save.** Then press "Open gripper".

## 17. `to_reject35`: from the 3.5″ bench exit to the reject container

Needed when "Sort HDD 3.5″" is switched on and the defect rate is above 0. Defective HDDs 3.5″ go along this path into the reject container. The drive button drives the chain to the end of `out_bench35`. Take an HDD 3.5″ into the gripper there with "Test grasp" and support the arm.

- [ ] **P1 end of `out_bench35`:** W right away.
- [ ] **P2 intermediate point** around obstacles, keeping clear of the 2.5″ bench.
- [ ] **P3 intermediate point** around obstacles.
- [ ] **P4:** 10 to 15 cm above the reject container.
- [ ] **P5 drop pose:** press "Finish at the end of to_reject", without `to_reject` "Finish at the end of to_reject25".
- [ ] **Save.** Then press "Open gripper".

## Check and test

- [ ] **Status chips green.** In the sorting cycle above all "Paths" (all paths of the selected types) and "Paths connected" have to be green.
- [ ] **Test drive per route.** Drive the routes SSD, HDD 2.5″, HDD 3.5″, Reject, Defect 2.5″ and Defect 3.5″ one after another, hand on STOP. The confirmation dialog lists untaught direct moves. The only one expected there is the short step from the approach pose down to the seat in the bench.
- [ ] **Dry run per container,** without a part.
- [ ] **"Measure only"** with one real part per type. This checks grasping, lift, weighing and putting back.
- [ ] **"Sort part" one by one,** one part per type.
- [ ] **Auto mode.**
- [ ] **Raise the speed step by step.**
