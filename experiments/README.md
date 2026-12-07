# Archived simulation data

All files in this directory come from completed Gazebo runs. The release demos and checks write fresh outputs to the ignored `results/` directory.

| File | Evidence |
| --- | --- |
| [dynamic-localization.json](dynamic-localization.json) | Camera-only dynamic position estimate compared with independent Gazebo ball pose. |
| [first-bounce.json](first-bounce.json) | Horizontal first-contact errors across the nominal trajectories. |
| [two-stage-interception.json](two-stage-interception.json) | Independent benchmark with six nominal runs. Virtual X varies by case; event lead uses the simulated publication and crossing times. |
| [intercept-example/](intercept-example/) | Raw pose, table contacts, vision point stream and locked A/B event CSV for `valid_2`, whose virtual plane is X = 0.800 m. Used for the paired [X–Z and Y–Z plot](../docs/media/ab-interception.png). |
| [burger-motion.json](burger-motion.json), [gantry-motion.json](gantry-motion.json) | Measured actuator response and candidate selection. |
| [integrated-evaluation.json](integrated-evaluation.json) | Recorded full evaluation at X = 0.900 m, including nominal, abnormal, and fixed-paddle control runs. |
| [representative-contact.jsonstream](representative-contact.jsonstream) | Actual `ball_collision` / `paddle_face` contact sensor output. |

The [demo GIF](../docs/media/interception-demo.gif) uses timestamp-ordered RGB-D camera frames from the archived reference run. Playback is slowed and holds the last frame briefly. The camera overlay is the visual estimate. The true collision time comes from the independent contact stream.
