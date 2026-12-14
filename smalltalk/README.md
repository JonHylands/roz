# Smalltalk reference

The Squeak Smalltalk Roz code that the Python in `../python` was ported from. Kept as the
reference for behaviour; it is not run any more.

- `Roz-Jon.105.st`: the last committed Monticello package (31 May 2024), converted to LF line endings.
- `nov-2025-image-edits.st`: two methods changed in `Roz-64bit.image` in Nov 2025 but never committed
  (`Robot>>setupToRun` and `RozLeg>>doLegIK:`, with the clamped `acos` and a new tibia formula). These never ran on the robot, which loads the committed
  packages. The tibia formula is wrong: it puts every tibia about 150 units out. The Python keeps the clamp and the committed tibia formula.

The image, VM and Monticello history stay in the local `squeak/` and `monticello/` folders, which aren't
in git. The bundled VM can run a copy of the image headless to produce reference values:

    squeak/bin/squeak -vm-display-null <copy-of-image>.image script.st
