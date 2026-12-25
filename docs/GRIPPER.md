# How the gripper was built

The gripper in [`examples/gripper.datum`](../examples/gripper.datum) was written by an LLM in three rounds. After each round
the compiler checked it, and then the user looked at it in the viewer. These are the mistakes on the way. All output
is what `datum assembly` printed, only the lines that matter.

![The finished gripper](images/gripper.png)

## Round 1: a gripper

![The first version](images/gripper-v1.png)

The first complete version looked right and was wrong in two places. Two screws of the robot flange ran into
the lid (`cover`):

```
OBSTRUCTED: fastener at connector #7 — `ISO 4762 M3x12-7` cannot be put in: `cover` (part #20) is in its way: OBSTRUCTED
OBSTRUCTED: fastener at connector #8 — `ISO 4762 M3x12-8` cannot be put in: `cover` (part #20) is in its way: OBSTRUCTED
```

And in the middle of the stroke both links touched the lid:

```
  FAIL: `left/link` / `cover` — `left/link` and `cover` collide at driver 0.0554 (0.0216mm³ overlap)
  FAIL: `right/link` / `cover` — `right/link` and `cover` collide at driver 0.0554 (0.0216mm³ overlap)
```

The LLM moved the screws and made the lid's sleeves 1 mm thinner. Then everything passed.

### 20 mm wider

The gripper is written so that one number makes it open wider: `size(widest: 80mm)`. The LLM tried it. In the
position the gripper is drawn in, nothing touched:

```
collision: 231 pair(s) clear, 0 colliding, 0 indeterminate
```

But datum also moves the machine:

```
FAIL: motion of slide #0 from 0.000mm to 9.300mm (257 samples, 1 joint(s) moving with it): 45 moving pair(s) certified clear, 0 clear at every sample
  FAIL: `left/push_link` / `cover` — `left/push_link` and `cover` collide at driver 5.2315 (0.0330mm³ overlap)
  FAIL: `right/push_link` / `cover` — `right/push_link` and `cover` collide at driver 5.2315 (0.0330mm³ overlap)
```

| Jaws at 30 mm: clear | Fully open: the link cuts into the lid | After the fix |
| --- | --- | --- |
| ![The link passes the sleeve of the lid](images/gripper-link-30mm.png) | ![The link overlaps the sleeve of the lid](images/gripper-link-open.png) | ![The link clears the sleeve again](images/gripper-link-fixed.png) |

The arms had grown with the number, but the point where the link takes hold of the arm had not. It was a fixed
26 mm; now it is a share of the arm. Grippers for 60, 80 and 100 mm pass since.

## Round 2: motor, bought screws, robot flange

The user looked at it in the viewer and asked for bought screws, a motor with a transmission, and a standard ISO
mounting. The LLM added a NEMA 17 motor, a pinion and a rack, and a flange to ISO 9409-1-50-4-M6. datum checks the
teeth of the pinion against the teeth of the rack over the whole stroke.

## Round 3: off the robot

![Step 12 of the mounting: the arms go on while the plate is already on the robot. The user clicked one of its screws](images/viewer.png)

Then the user played the mounting steps. The screws to the robot sit behind the motor and the crosshead, so the gripper had to be
built up on the robot. datum had only warned about it:

```
[W0369] Warning: the 2 bolts `M6x16` are covered by `motor` (part #3), which stands around the machine and is not mounted: you can put them in before the machine is set up there, but not loosen them there
[W0369] Warning: the bolt `M6x16` is covered by `crosshead` (part #6), which goes in later: you can put it in, but to loosen it you have to take `crosshead` (part #6) off first
```

The user wrote into the viewer that this is bad, and the LLM changed it: the plate goes on the robot first, the
gripper is finished on the bench, slides on in one piece and is held by four screws from the outside.

![The finished gripper in front of the plate on the robot](images/gripper-goes-on.png)

## What datum did not do

- It did not call the bad mounting order a mistake. The order was possible, only impractical. That took a person.
- It cannot check two gears that turn together with the rack yet, so the gripper has no gear reduction.
- It raised one false alarm: a chamfered screw head "collided" with the part below it. The LLM left the chamfer out.
- It left one check of the first version undecided, because of a bug of its own.
- The strength of the finished gripper has not been checked yet.
