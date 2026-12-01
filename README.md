# SmartNeedleROS2-3DSlicer

A separate 3D Slicer module for displaying needle shape directly from a ROS 2
`geometry_msgs/msg/PoseArray` topic through SlicerROS2. Inspired by Mariana
Bernardes' [SmartNeedleIGTL module](https://github.com/maribernardes/SmartNeedleIGTL-3DSlicer).
The original module is unchanged. No OpenIGTLink connection or CurveMaker is needed.

## Load in Slicer

1. Use your working SlicerROS2-enabled Slicer installation and ROS environment.
2. In **Edit → Application Settings → Modules → Additional module paths**, add
   `/home/mariana/ws_smart/src/SmartNeedleROS2-3DSlicer/SmartNeedleROS2`.
3. Restart Slicer and select **IGT → Smart Needle ROS2**.
4. Run the mock FBG server and shape pipeline in your terminals as before.
5. Keep topic `/needle/state/current_shape` and expected frame `needle_base`.
6. Click **Start**, then use Slicer's reset/focal-point view control to fit the needle.
7. **Save shape snapshot** makes an independent model, frozen in the current
   display coordinates. **Stop** removes only this module's subscription/node.

This directory is a Slicer extension source, not a ROS/colcon package. It can
also be built against a Slicer build using the included CMake files.

## Required topic contract

- Input positions: **meters**, orientations: genuine quaternions.
- Frame: `needle_base` by default; configurable expected frame must match exactly.
- Poses ordered base to tip, at least two points; last point is the tip.
- The SlicerROS2 generated `PoseArray` wrapper provides `GetHeader()` and
  `GetPoses()` (matrices whose translations are already **millimeters**).
- The module does **not** apply any additional unit scaling or RAS/LPS flip.
- Current shape pipeline headers carry receipt time, not validated acquisition
  time. Display reports that original stamp without changing its meaning.

The locally modified FBG package meets the units/frame contract. Unmodified
upstream millimeter output must not be used directly. A shape of length 100 mm
must publish a straight tip near z=0.1 m and appear near z=100 mm in Slicer.

## Coordinate placement

With no parent transform, the shape displays in local needle-base coordinates;
this does **not** establish MRI registration. Select an existing Slicer transform
representing needle_base → Slicer world for registered placement. The transform
may be maintained through your existing SlicerROS2 TF integration. This module
never broadcasts TF, assumes no mounting offset, and changes no TF ownership.
The tip readout is explicitly in the incoming frame, even when the model has a
parent transform. Calibrate the mounting and coordinate conventions separately.

## Behavior

The UI checks the latest message at up to 20 Hz, allowing the sensor to publish
faster without rendering every sample. It shows frame, source stamp, point count,
and local tip coordinates. No new messages for two seconds hides the live model
and reports stale data; invalid/empty shapes or unexpected frames also hide it.
The timeout measures arrival in Slicer, not sensor acquisition age. This is a
visualization module, not a control or safety monitor.

Closing the scene stops reception. Reload the module before starting in a new
scene. Multiple copies of the legacy module can coexist because this module
uses distinct names and its own ROS node. No robot commands are published.

## Validation

`SmartNeedleROS2Test` covers unchanged millimeter-valued converted geometry,
frame rejection, and snapshot independence inside Slicer. Real ROS loopback and
widget checks are run separately during development. End-to-end display with
live FBG output and the calibrated robot mounting still needs user validation.
