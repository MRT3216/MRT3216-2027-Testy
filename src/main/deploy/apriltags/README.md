# Practice tag maps

AprilTag maps for our own practice field, in the WPILib field layout JSON format (the same format
WPICal writes and PhotonVision imports). The official field never needs a file here: it comes from
WPILib (`VisionConstants.FIELD_TYPE`).

To use one, set `VisionConstants.PRACTICE_TAG_MAP` to its file name, on a practice branch only.
Keep it blank on main.

Safety: if the robot connects to a real field (FMS attached) while a practice map is loaded,
vision stops correcting the pose and the X-button drive-to-tag is disabled until the code restarts
(also when the practice map failed to load, since the coprocessors may still hold it),
and a high alert asks you to clear the
setting and redeploy. A file
that is missing or broken falls back to the official map with a high alert. The loaded map is logged
under `Vision/TagMap/Name`.

Writing a map:

- `field-dimensions`: the size of the practice area in meters. Vision rejects poses outside it.
- `field-tags`: each tag's `ID` and `pose`. The translation is the tag center in meters from your
  chosen origin corner (x along the long wall, y to its left, z up). The rotation is the way the tag
  faces, as a quaternion; for a vertical tag facing yaw angle a: W = cos(a/2), Z = sin(a/2), X = Y = 0.
- Upload the same map to every PhotonVision coprocessor (Settings, Device Control, Import Settings,
  AprilTag Layout), and the matching `.fmap` to the Limelight if it is on.

`practice-example.json` shows the format; it is not a real field. Name real maps after the place
and commit them with the date and how they were measured (tape measure or WPICal).
