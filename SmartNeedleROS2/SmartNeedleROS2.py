#=========================================================================

#  Program:   Smart Needle ROS2 - Slicer Module
#  Language:  Python

#  SmartTemplate robot and needle visualization through SlicerROS2 (ROS meters).

#=========================================================================
import os
import vtk, qt, ctk, slicer
from slicer.ScriptedLoadableModule import *
import time
import json
import math
import uuid
import logging
import importlib
import xml.etree.ElementTree as ET

# Z-frame registration (in a subfolder so Slicer does not load it as a module of its own)
from SmartNeedleROS2Lib import Registration

# Robot published by smart_template_cpp/robot.launch.py
ROBOT_NAME = "SmartTemplate"
ROBOT_STATE_PUBLISHER = "/robot_state_publisher"
ROBOT_DESCRIPTION_PARAMETER = "robot_description"
ROBOT_DESCRIPTION_PACKAGE = "smart_template_description"  # holds the robot meshes
ROBOT_DISCOVERY_TIMEOUT_S = 3.0

# Robot link model colors, matched by keyword in the model name (SlicerROS2 names them e.g.
# base_link_model_0). Models whose names match none of these keep SlicerROS2's default color.
ROBOT_LINK_COLORS = [("base_link", (0.5, 0.25, 0.0)),         # amber
                     ("vertical_link", (0.96, 0.95, 0.88)),  # off-white
                     ("horizontal_link", (0.5, 0.5, 0.5)),       # grey
                     ("needle_link", (1.0, 1.0, 0.0))]         # yellow
ROBOT_COLORING_TIMEOUT_S = 15.0

# Robot control through smart_template_node, the same interfaces the SmartTemplate rqt GUI uses
CONTROL_JOINTS = ["horizontal_joint", "insertion_joint", "vertical_joint"]  # robot node order: x, y, z
MOVE_ACTION = "/stage/move_and_observe"
COMMAND_SERVICE = "/stage/command"
JOINT_STATES_TOPIC = "/joint_states"
MOVE_EPSILON_MM = 0.3

# Registration is published to world_pose_listener (smart_template_cpp), which broadcasts it as
# the static transform world -> base_link. world is the scanner's RAS frame in meters.
WORLD_POSE_TOPIC = "/world_pose"
WORLD_FRAME = "world"
ROBOT_BASE_FRAME = "base_link"
PUBLISH_CONFIRM_TIMEOUT_S = 5.0
PUBLISH_RETRY_INTERVAL_S = 1.0
PUBLISH_TOLERANCE_MM = 0.01

# Status text colors, readable on Slicer's light and dark themes ("" = default text color)
STATUS_COLORS = {"idle": "", "busy": "#F0A030", "ok": "#4CAF50", "error": "#E05050"}

# Control Panel button colors: normal, pressed, and greyed out while disconnected
BLUE_BUTTON_STYLE = ("QPushButton {background-color: #16417C; color: white}"
                     "QPushButton:pressed {background-color: #0D2A52}"
                     "QPushButton:disabled {background-color: #4D5D73; color: #A0A0A0}")
RED_BUTTON_STYLE = ("QPushButton {background-color: #B22222; color: white}"
                    "QPushButton:pressed {background-color: #7F1818}"
                    "QPushButton:disabled {background-color: #6E4A4A; color: #A0A0A0}")
GREEN_BUTTON_STYLE = ("QPushButton {background-color: #2E7D32; color: white}"
                      "QPushButton:pressed {background-color: #1B5E20}"
                      "QPushButton:disabled {background-color: #4A6E4C; color: #A0A0A0}")

# Needle insertion with trajcontrol_node (ros2_trajcontrol_cpp). Slicer sends the planning points
# as geometry_msgs/PointStamped in the world frame (RAS, meters); trajcontrol reports on its status
# topic and takes commands as std_srvs/Trigger services.
TRAJCONTROL_NODE = "/trajcontrol"
TRAJCONTROL_STATUS_TOPIC = TRAJCONTROL_NODE + "/status"
TRAJCONTROL_COMMANDS = {"line_up": "Line up", "advance": "Advance", "step": "Step", "reset": "Reset"}
PLANNING_TARGET_TOPIC = "/planning/target"
PLANNING_SKIN_ENTRY_TOPIC = "/planning/skin_entry"
SKIN_ENTRY_NODE_NAME = "SkinEntry"
TARGET_NODE_NAME = "Target"
PLAN_POINT_COLORS = {SKIN_ENTRY_NODE_NAME: (0.2, 0.8, 0.2), TARGET_NODE_NAME: (1.0, 0.2, 0.2)}
DEFAULT_STEP_PERIOD_S = 5.0
# Arrow for the next step's lateral correction, on the needle at the skin entry depth
CORRECTION_ARROW_NAME = "NextCorrectionArrow"
CORRECTION_ARROW_COLOR = (1.0, 0.6, 0.0)            # orange
CORRECTION_ARROW_SATURATED_COLOR = (0.9, 0.1, 0.1)  # red: at the safety limit
CORRECTION_ARROW_MIN_MM = 0.05                      # smaller corrections show no arrow
DEFAULT_CORRECTION_ARROW_SCALE = 5.0
# Ghost of the sensed needle shape just before the latest step, to compare the bending that the
# step corrected with the needle after it. Its hub end is where the needle guide was.
PREVIOUS_SHAPE_GHOST_NAME = "PreviousShapeGhost"
PREVIOUS_SHAPE_GHOST_COLOR = (0.4, 0.6, 1.0)  # blue, like the live shape
PREVIOUS_SHAPE_GHOST_OPACITY = 0.35
# Faint arrow for the latest step's correction, from the ghost toward the needle now
LAST_CORRECTION_ARROW_NAME = "LastCorrectionArrow"
LAST_CORRECTION_ARROW_OPACITY = 0.35
# trajcontrol states (TrajectoryStatus.state) as shown to the user, and those that allow each command
TRAJECTORY_STATE_NAMES = {"no_plan": "No plan", "planned": "Planned", "lining_up": "Lining up with the target",
                          "lined_up": "Lined up with the target", "advancing": "Advancing to the skin entry",
                          "ready": "At the skin entry", "stepping": "Stepping", "stepped": "Step done",
                          "final_step": "Target depth reached (Step to record the final tip)", "finished": "Finished"}
PLAN_STATES = ["no_plan", "planned"]
LINE_UP_STATES = ["planned", "lined_up"]
ADVANCE_STATES = ["lined_up"]
STEP_STATES = ["ready", "stepped", "final_step"]

NEEDLE_MODEL_NAME = "ROS2NeedleModel"
# Needle shape from FBGS-ROS2-pipeline (curvature_processor_node). Its frame is a link of the robot
# (needle_link -> needle in smart_template_description), so the shape is shown on the robot.
NEEDLE_SHAPE_TOPIC = "/needle/state/current_shape"
NEEDLE_SHAPE_FRAME = "needle"
# Units of the shape positions. ROS uses meters, but FBGS-ROS2-pipeline publishes millimeters.
NEEDLE_SHAPE_UNITS = {"mm (FBGS-ROS2)": 0.001, "m (ROS standard)": 1.0}  # scale after SlicerROS2's m -> mm conversion
NEEDLE_STALE_TIMEOUT_S = 2.0

SLICERROS2_MISSING_MESSAGE = (
  "SlicerROS2 is not available in this Slicer.\n\n"
  "Build SlicerROS2 against this Slicer and start Slicer from a terminal "
  "where ROS 2 is sourced, with:\n"
  "    ros2 run slicer_ros2_module slicer")

class SmartNeedleROS2(ScriptedLoadableModule):
  def __init__(self, parent):
    ScriptedLoadableModule.__init__(self, parent)
    self.parent.title = "Smart Needle ROS2"
    self.parent.categories = ["IGT"]
    # SlicerROS2 ("ROS2") is checked at runtime instead of listed here, so this
    # module still loads without it and can explain what is missing.
    self.parent.dependencies = []
    self.parent.contributors = ["Mariana Bernardes (BWH), Franklin King (BWH)"]
    self.parent.helpText = """
    Load the SmartTemplate robot and receive needle PoseArray data through SlicerROS2.
    ROS positions must be meters; SlicerROS2 converts to mm.
"""
    self.parent.acknowledgementText = """Based on the SmartNeedleIGTL workflow."""
    # Set module icon from Resources/Icons/<ModuleName>.png
    moduleDir = os.path.dirname(self.parent.path)
    for iconExtension in ['.svg', '.png']:
      iconPath = os.path.join(moduleDir, 'Resources/Icons', self.__class__.__name__ + iconExtension)
      if os.path.isfile(iconPath):
        parent.icon = qt.QIcon(iconPath)
        break

class SmartNeedleROS2Widget(ScriptedLoadableModuleWidget):
  def __init__(self, parent=None):
    ScriptedLoadableModuleWidget.__init__(self, parent)
    self.logic = None
    self.closeObserver = None
    self.robotDiscoveryDeadline = 0.0
    self.robotColoringDeadline = 0.0
    self.robotModelCount = 0
    self.robotModelCountStableTicks = 0
    self.appliedJointLimits = None
    self.lastJointStateCount = 0
    self.registrationLogic = None
    self.validRegistration = False
    self.zframePose = None  # Z-frame in base_link [m] from robot_description, the zframe_config the robot was launched with
    self.appliedRobotDescription = None
    self.publishedMatrix = None
    self.publishDeadline = 0.0
    self.publishRetryTime = 0.0
    self.sentPlan = None  # (skin entry, target) RAS [mm] last sent to trajcontrol
    self.nextAutoStepTime = 0.0
    self.autoStepStatusCount = 0
    self.autoStepResponseCount = 0

  def cleanup(self):
    # Called on module reload and on application exit. Safe to call more than once.
    if self.logic is None:
      return
    self.stopRobotDiscovery()
    self.robotColoringTimer.stop()
    self.publishTimer.stop()
    self.trajectoryTimer.stop()
    self.stopControl()
    self.stopNeedle()
    self.removeObservers()
    self.manualRegistrationTransformSliders.setMRMLTransformNode(None)
    self.manualRegistrationTransformSliders.reset()
    self.manualRegistrationRotationSliders.setMRMLTransformNode(None)
    self.manualRegistrationRotationSliders.reset()

  def onReload(self):
    # Slicer reloads only this file; reload the registration code as well
    importlib.reload(Registration)
    ScriptedLoadableModuleWidget.onReload(self)

  def removeObservers(self):
    if self.closeObserver:
      slicer.mrmlScene.RemoveObserver(self.closeObserver)
      self.closeObserver = None

  def setup(self):
    ScriptedLoadableModuleWidget.setup(self)
    self.logic = SmartNeedleROS2Logic()
    zframeConfigsPath = os.path.join(os.path.dirname(slicer.util.modulePath(self.__module__)), "Resources", "ZFrameConfigs")
    self.registrationLogic = Registration.ZFrameRegistrationLogic(zframeConfigsPath)

    # ------------------------------------ Robot Initialization UI ------------------------------------
    self.robotCollapsibleButton = ctk.ctkCollapsibleButton()
    self.robotCollapsibleButton.text = "Robot Initialization"
    self.robotCollapsibleButton.collapsed = False
    self.layout.addWidget(self.robotCollapsibleButton)
    robotLayout = qt.QFormLayout(self.robotCollapsibleButton)

    addRobotFont = qt.QFont()
    addRobotFont.setPointSize(18)
    addRobotFont.setBold(False)
    self.addRobotButton = qt.QPushButton("Add Robot")
    self.addRobotButton.setFont(addRobotFont)
    self.addRobotButton.setMinimumHeight(40)
    self.addRobotButton.setStyleSheet(BLUE_BUTTON_STYLE)
    self.addRobotButton.toolTip = f"Load the robot model from {ROBOT_STATE_PUBLISHER} through SlicerROS2. The robot must already be running."
    self.addRobotButton.enabled = True
    self.addRobotButton.connect('clicked()', self.onAddRobot)
    robotLayout.addRow(self.addRobotButton)

    self.robotStatusLabel = qt.QLabel()
    self.robotStatusLabel.wordWrap = True
    robotLayout.addRow("Status: ", self.robotStatusLabel)

    self.robotDiscoveryTimer = qt.QTimer()
    self.robotDiscoveryTimer.setInterval(100)
    self.robotDiscoveryTimer.connect('timeout()', self.onRobotDiscoveryTick)

    # Colors the link models, which SlicerROS2 adds shortly after the robot node
    self.robotColoringTimer = qt.QTimer()
    self.robotColoringTimer.setInterval(250)
    self.robotColoringTimer.connect('timeout()', self.onRobotColoringTick)
    # -------------------------------------- ----------  --------------------------------------

    # ----------------------------------------- Registration UI -----------------------------------------
    # Z-frame registration as in BRP_ProstateTemplateBiopsy (code in SmartNeedleROS2Lib/Registration.py)
    self.registrationCollapsibleButton = ctk.ctkCollapsibleButton()
    self.registrationCollapsibleButton.text = "Registration"
    self.registrationCollapsibleButton.collapsed = False
    self.layout.addWidget(self.registrationCollapsibleButton)
    registrationLayout = qt.QFormLayout(self.registrationCollapsibleButton)

    self.zFrameVolumeSelector = slicer.qMRMLNodeComboBox()
    self.zFrameVolumeSelector.nodeTypes = ["vtkMRMLScalarVolumeNode"]
    self.zFrameVolumeSelector.hideChildNodeTypes = ["vtkMRMLLabelMapVolumeNode"]
    self.zFrameVolumeSelector.noneEnabled = True
    self.zFrameVolumeSelector.addEnabled = False
    self.zFrameVolumeSelector.removeEnabled = False
    self.zFrameVolumeSelector.setMRMLScene(slicer.mrmlScene)
    self.zFrameVolumeSelector.toolTip = "MR image of the Z-frame"
    registrationLayout.addRow("Z-Frame Image: ", self.zFrameVolumeSelector)

    registerFont = qt.QFont()
    registerFont.setPointSize(18)
    registerFont.setBold(False)
    self.registrationButton = qt.QPushButton("Register")
    self.registrationButton.setStyleSheet(BLUE_BUTTON_STYLE)
    self.registrationButton.setFont(registerFont)
    self.registrationButton.toolTip = "Start registration process for Z-Frame"
    self.registrationButton.enabled = True
    self.registrationButton.connect('clicked()', self.onRegister)
    registrationLayout.addRow(self.registrationButton)

    self.validRegistrationLabel = qt.QLabel()
    self.validRegistrationLabel.text = ""
    self.validRegistrationLabel.setAlignment(qt.Qt.AlignCenter)
    registrationLayout.addRow(self.validRegistrationLabel)

    self.zframeConfigSelector = qt.QComboBox()
    self.zframeConfigSelector.addItems([zframeConfig["name"] for zframeConfig in Registration.ZFRAME_CONFIGS])
    self.zframeConfigSelector.connect('currentIndexChanged(int)', self.onZFrameConfigChanged)
    registrationLayout.addRow("Z-Frame Config: ", self.zframeConfigSelector)

    self.flipZFrameCheckBox = qt.QCheckBox("Flip Z-frame direction")
    self.flipZFrameCheckBox.connect('toggled(bool)', self.onFlipZFrame)
    registrationLayout.addRow(self.flipZFrameCheckBox)
    self.onZFrameConfigChanged()

    registrationParametersGroupBox = ctk.ctkCollapsibleGroupBox()
    registrationParametersGroupBox.title = "Automatic Registration Parameters"
    registrationParametersGroupBox.collapsed = True
    registrationParametersLayout = qt.QFormLayout(registrationParametersGroupBox)
    registrationLayout.addRow(registrationParametersGroupBox)

    self.thresholdSliderWidget = ctk.ctkSliderWidget()
    self.thresholdSliderWidget.setToolTip("Set range for threshold percentage for isolating registration fiducial markers")
    self.thresholdSliderWidget.setDecimals(2)
    self.thresholdSliderWidget.minimum = Registration.THRESHOLD_MINIMUM
    self.thresholdSliderWidget.maximum = Registration.THRESHOLD_MAXIMUM
    self.thresholdSliderWidget.singleStep = 0.01
    self.thresholdSliderWidget.value = Registration.DEFAULT_THRESHOLD_PERCENTAGE
    registrationParametersLayout.addRow("Threshold Percentage:", self.thresholdSliderWidget)

    self.fiducialSizeSliderWidget = ctk.ctkRangeWidget()
    self.fiducialSizeSliderWidget.setToolTip("Set range for fiducial size for isolating registration fiducial markers")
    self.fiducialSizeSliderWidget.setDecimals(0)
    self.fiducialSizeSliderWidget.maximum = 5000
    self.fiducialSizeSliderWidget.minimum = 0
    self.fiducialSizeSliderWidget.singleStep = 1
    self.fiducialSizeSliderWidget.maximumValue = Registration.DEFAULT_FIDUCIAL_SIZE_MAXIMUM
    self.fiducialSizeSliderWidget.minimumValue = Registration.DEFAULT_FIDUCIAL_SIZE_MINIMUM
    registrationParametersLayout.addRow("Fiducial Size Range:", self.fiducialSizeSliderWidget)

    self.borderMarginSliderWidget = ctk.ctkSliderWidget()
    self.borderMarginSliderWidget.setToolTip("Margin [voxels] at the image border; islands touching it are removed")
    self.borderMarginSliderWidget.setDecimals(0)
    self.borderMarginSliderWidget.minimum = 0
    self.borderMarginSliderWidget.maximum = 50
    self.borderMarginSliderWidget.singleStep = 1
    self.borderMarginSliderWidget.value = Registration.DEFAULT_BORDER_MARGIN
    registrationParametersLayout.addRow("Border Removal Margin:", self.borderMarginSliderWidget)

    self.removeOrientationCheckBox = qt.QCheckBox("Remove orientation from registration transform")
    self.removeOrientationCheckBox.setChecked(Registration.DEFAULT_REMOVE_ORIENTATION)
    registrationParametersLayout.addRow(self.removeOrientationCheckBox)

    self.removeBorderIslandsCheckBox = qt.QCheckBox("Remove segment islands on border of volume")
    self.removeBorderIslandsCheckBox.setChecked(Registration.DEFAULT_REMOVE_BORDER_ISLANDS)
    registrationParametersLayout.addRow(self.removeBorderIslandsCheckBox)

    self.repairFiducialImageCheckBox = qt.QCheckBox("Attempt repair of fiducial image")
    self.repairFiducialImageCheckBox.setChecked(Registration.DEFAULT_REPAIR_FIDUCIALS)
    registrationParametersLayout.addRow(self.repairFiducialImageCheckBox)

    self.retryFailedRegistrationCheckBox = qt.QCheckBox("Re-attempt registration with different settings upon failure")
    self.retryFailedRegistrationCheckBox.setChecked(Registration.DEFAULT_RETRY_FAILED)
    registrationParametersLayout.addRow(self.retryFailedRegistrationCheckBox)

    self.manualRegistrationGroupBox = ctk.ctkCollapsibleGroupBox()
    self.manualRegistrationGroupBox.title = "Manual Registration"
    self.manualRegistrationGroupBox.collapsed = True
    manualRegistrationLayout = qt.QVBoxLayout(self.manualRegistrationGroupBox)
    registrationLayout.addRow(self.manualRegistrationGroupBox)

    self.manualRegistrationTransformSliders = slicer.qMRMLTransformSliders()
    self.manualRegistrationTransformSliders.setWindowTitle("Translation")
    self.manualRegistrationTransformSliders.TypeOfTransform = slicer.qMRMLTransformSliders.TRANSLATION
    self.manualRegistrationTransformSliders.setDecimals(3)
    manualRegistrationLayout.addWidget(self.manualRegistrationTransformSliders)

    self.manualRegistrationRotationSliders = slicer.qMRMLTransformSliders()
    self.manualRegistrationRotationSliders.setWindowTitle("Rotation")
    self.manualRegistrationRotationSliders.TypeOfTransform = slicer.qMRMLTransformSliders.ROTATION
    self.manualRegistrationRotationSliders.setDecimals(3)
    manualRegistrationLayout.addWidget(self.manualRegistrationRotationSliders)

    manualRegistrationFooterWidget = qt.QWidget()
    manualRegistrationLayout.addWidget(manualRegistrationFooterWidget)
    manualRegistrationFooterLayout = qt.QHBoxLayout(manualRegistrationFooterWidget)

    self.identityButton = qt.QPushButton("Identity")
    self.identityButton.toolTip = "Set Z-Frame calibration matrix to be Identity"
    self.identityButton.setMaximumWidth(100)
    self.identityButton.connect('clicked()', self.onIdentity)
    manualRegistrationFooterLayout.addWidget(self.identityButton)

    manualRegisterFont = qt.QFont()
    manualRegisterFont.setPointSize(12)
    manualRegisterFont.setBold(False)
    self.useManualRegistrationButton = qt.QPushButton("Accept Manual Registration")
    self.useManualRegistrationButton.setStyleSheet(BLUE_BUTTON_STYLE)
    self.useManualRegistrationButton.setFont(manualRegisterFont)
    self.useManualRegistrationButton.toolTip = "Flag module to accept manual registration"
    self.useManualRegistrationButton.connect('clicked()', self.onUseManualRegistration)
    manualRegistrationFooterLayout.addWidget(self.useManualRegistrationButton)

    self.setManualRegistrationTransform(self.registrationLogic.getZFrameTransformNode())

    # Z-frame pose on the robot: zframe_pose in robot_description, from the zframe_config the robot was launched with.
    # Set as the zframe_pose transform under ZFrameTransform, with the robot's base_link under it.
    self.zframePoseLabel = qt.QLabel()
    self.zframePoseLabel.wordWrap = True
    self.zframePoseLabel.toolTip = ("Where the Z-frame is mounted on the robot: zframe_pose in robot_description, "
                                    "set by the zframe_config launch argument of robot.launch.py")
    registrationLayout.addRow("Z-Frame Pose: ", self.zframePoseLabel)

    publishFont = qt.QFont()
    publishFont.setPointSize(18)
    publishFont.setBold(False)
    self.publishRegistrationButton = qt.QPushButton("Publish Registration")
    self.publishRegistrationButton.setStyleSheet(BLUE_BUTTON_STYLE)
    self.publishRegistrationButton.setFont(publishFont)
    self.publishRegistrationButton.toolTip = (f"Publish the robot's pose in RAS (ZFrameTransform * inverse(zframe_pose)) on {WORLD_POSE_TOPIC}, "
                                              f"which the robot broadcasts as TF {WORLD_FRAME} -> {ROBOT_BASE_FRAME}")
    self.publishRegistrationButton.connect('clicked()', self.onPublishRegistration)
    registrationLayout.addRow(self.publishRegistrationButton)

    self.publishStatusLabel = qt.QLabel()
    self.publishStatusLabel.wordWrap = True
    registrationLayout.addRow("Status: ", self.publishStatusLabel)
    self.setStatus(self.publishStatusLabel, "Not published", "idle")

    # Waits for TF to show the published registration, publishing again until it does
    self.publishTimer = qt.QTimer()
    self.publishTimer.setInterval(100)
    self.publishTimer.connect('timeout()', self.onPublishTick)

    self.updateZFramePose()
    # -------------------------------------- ----------  --------------------------------------

    # ------------------------------------- Sensorized Needle UI -------------------------------------
    self.needleCollapsibleButton = ctk.ctkCollapsibleButton()
    self.needleCollapsibleButton.text = "Sensorized Needle"
    self.needleCollapsibleButton.collapsed = False
    self.layout.addWidget(self.needleCollapsibleButton)
    needleLayout = qt.QFormLayout(self.needleCollapsibleButton)

    self.shapeTopicBox = qt.QLineEdit(NEEDLE_SHAPE_TOPIC)
    self.shapeTopicBox.toolTip = "geometry_msgs/PoseArray topic that publishes the needle shape"
    needleLayout.addRow("Shape Topic: ", self.shapeTopicBox)

    self.expectedFrameBox = qt.QLineEdit(NEEDLE_SHAPE_FRAME)
    self.expectedFrameBox.toolTip = ("Shapes whose header.frame_id differs from this are rejected. "
                                     "When the robot is loaded and has a link of this name, the shape is shown on it.")
    needleLayout.addRow("Expected Frame: ", self.expectedFrameBox)

    self.shapeUnitsSelector = qt.QComboBox()
    self.shapeUnitsSelector.addItems(list(NEEDLE_SHAPE_UNITS.keys()))
    self.shapeUnitsSelector.toolTip = "Units of the shape positions. FBGS-ROS2-pipeline publishes millimeters."
    needleLayout.addRow("Shape Units: ", self.shapeUnitsSelector)

    self.parentTransformSelector = slicer.qMRMLNodeComboBox()
    self.parentTransformSelector.nodeTypes = ["vtkMRMLLinearTransformNode"]
    self.parentTransformSelector.noneEnabled = True
    self.parentTransformSelector.addEnabled = False
    self.parentTransformSelector.removeEnabled = False
    self.parentTransformSelector.setMRMLScene(slicer.mrmlScene)
    self.parentTransformSelector.toolTip = ("Optional transform to show the shape under instead of the robot. "
                                            "None: on the robot's link named by Expected Frame, if the robot is loaded.")
    self.parentTransformSelector.connect('currentNodeChanged(vtkMRMLNode*)', self.logic.setParentTransform)
    needleLayout.addRow("Display Parent Transform: ", self.parentTransformSelector)

    self.startNeedleButton = qt.QPushButton("Start")
    self.startNeedleButton.toolTip = "Subscribe to the shape topic and display the needle"
    self.startNeedleButton.enabled = True
    self.startNeedleButton.connect('clicked()', self.onToggleNeedle)
    needleLayout.addRow(self.startNeedleButton)

    self.saveSnapshotButton = qt.QPushButton("Save Shape Snapshot")
    self.saveSnapshotButton.toolTip = "Copy the current needle shape into a new model"
    self.saveSnapshotButton.enabled = True
    self.saveSnapshotButton.connect('clicked()', self.onSaveSnapshot)
    needleLayout.addRow(self.saveSnapshotButton)

    self.needleStatusLabel = qt.QLabel("Stopped")
    self.needleStatusLabel.wordWrap = True
    needleLayout.addRow("Status: ", self.needleStatusLabel)

    self.needleTipLabel = qt.QLabel("—")
    needleLayout.addRow("Tip: ", self.needleTipLabel)

    self.needleUpdateTimer = qt.QTimer()
    self.needleUpdateTimer.setInterval(50)
    self.needleUpdateTimer.connect('timeout()', self.onNeedleUpdateTick)
    # -------------------------------------- ----------  --------------------------------------

    # ------------------------------ Trajectory Planning and Control UI ------------------------------
    # Needle insertion with trajcontrol_node (ros2_trajcontrol_cpp): Slicer sends the skin entry and
    # target, then asks trajcontrol to line up, advance to the skin entry and step. trajcontrol moves
    # the robot and corrects each step from the needle tip, and reports on /trajcontrol/status.
    self.trajectoryCollapsibleButton = ctk.ctkCollapsibleButton()
    self.trajectoryCollapsibleButton.text = "Trajectory Planning and Control"
    self.trajectoryCollapsibleButton.collapsed = False
    self.layout.addWidget(self.trajectoryCollapsibleButton)
    trajectoryLayout = qt.QVBoxLayout(self.trajectoryCollapsibleButton)

    # Planning: one markup point each for the skin entry and the target
    planningGroupBox = qt.QGroupBox("Planning")
    trajectoryLayout.addWidget(planningGroupBox)
    planningLayout = qt.QGridLayout(planningGroupBox)

    self.placeSkinEntryButton = qt.QPushButton("Place Skin Entry")
    self.placeSkinEntryButton.toolTip = "Click in a view to place the skin entry point (replaces the current one)"
    self.placeSkinEntryButton.connect('clicked()', lambda: self.onPlacePlanPoint(SKIN_ENTRY_NODE_NAME))
    planningLayout.addWidget(self.placeSkinEntryButton, 0, 0)
    self.skinEntryLabel = qt.QLabel("Not placed")
    planningLayout.addWidget(self.skinEntryLabel, 0, 1)

    self.placeTargetButton = qt.QPushButton("Place Target")
    self.placeTargetButton.toolTip = "Click in a view to place the target point (replaces the current one)"
    self.placeTargetButton.connect('clicked()', lambda: self.onPlacePlanPoint(TARGET_NODE_NAME))
    planningLayout.addWidget(self.placeTargetButton, 1, 0)
    self.targetLabel = qt.QLabel("Not placed")
    planningLayout.addWidget(self.targetLabel, 1, 1)

    self.sendPlanButton = qt.QPushButton("Send Target and Skin Entry")
    self.sendPlanButton.toolTip = ("Send both points to trajcontrol (in the world frame, so the registration must be published). "
                                   "trajcontrol inserts along the insertion axis, at the target's horizontal and vertical "
                                   "position, from the skin entry's depth.")
    self.sendPlanButton.setStyleSheet(BLUE_BUTTON_STYLE)
    self.sendPlanButton.connect('clicked()', self.onSendPlan)
    planningLayout.addWidget(self.sendPlanButton, 2, 0)
    self.planSentLabel = qt.QLabel("Not sent")
    planningLayout.addWidget(self.planSentLabel, 2, 1)
    planningLayout.setColumnStretch(1, 1)

    # Insertion: the trajcontrol commands, in order
    insertionGroupBox = qt.QGroupBox("Insertion")
    trajectoryLayout.addWidget(insertionGroupBox)
    insertionLayout = qt.QVBoxLayout(insertionGroupBox)

    positionLayout = qt.QHBoxLayout()
    self.lineUpButton = qt.QPushButton("Line Up with Target")
    self.lineUpButton.toolTip = "Move the needle guide to the target's horizontal and vertical position, without inserting"
    self.lineUpButton.connect('clicked()', lambda: self.logic.callTrajectory("line_up"))
    positionLayout.addWidget(self.lineUpButton)
    self.advanceButton = qt.QPushButton("Advance to Skin Entry")
    self.advanceButton.toolTip = "Insert the needle until its tip is at the skin entry"
    self.advanceButton.connect('clicked()', lambda: self.logic.callTrajectory("advance"))
    positionLayout.addWidget(self.advanceButton)
    insertionLayout.addLayout(positionLayout)

    self.stepButton = qt.QPushButton("Step")
    self.stepButton.toolTip = ("One insertion step, corrected from the needle tip. "
                               "After the last step, Step once more to record the final tip.")
    self.stepButton.setStyleSheet(BLUE_BUTTON_STYLE)
    self.stepButton.connect('clicked()', lambda: self.logic.callTrajectory("step"))
    insertionLayout.addWidget(self.stepButton)

    autoStepLayout = qt.QHBoxLayout()
    self.autoStepButton = qt.QPushButton("Step Continuously")
    self.autoStepButton.checkable = True
    self.autoStepButton.toolTip = ("Step automatically, one step per step period, until the insertion is finished "
                                   "(including the final tip). Stops on any error. Click again to stop.")
    self.autoStepButton.setStyleSheet(GREEN_BUTTON_STYLE)
    self.autoStepButton.connect('toggled(bool)', self.onAutoStepToggled)
    autoStepLayout.addWidget(self.autoStepButton)
    autoStepLayout.addWidget(qt.QLabel("Step period:"))
    self.stepPeriodBox = qt.QDoubleSpinBox()
    self.stepPeriodBox.decimals = 1
    self.stepPeriodBox.minimum = 0.5
    self.stepPeriodBox.maximum = 600.0
    self.stepPeriodBox.singleStep = 0.5
    self.stepPeriodBox.value = DEFAULT_STEP_PERIOD_S
    self.stepPeriodBox.suffix = " s"
    self.stepPeriodBox.toolTip = ("Time from the start of one step to the start of the next. "
                                  "If a move takes longer, the next step starts when it is done.")
    autoStepLayout.addWidget(self.stepPeriodBox)
    insertionLayout.addLayout(autoStepLayout)
    self.autoStepStatusLabel = qt.QLabel("")
    self.autoStepStatusLabel.wordWrap = True
    insertionLayout.addWidget(self.autoStepStatusLabel)

    self.resetTrajectoryButton = qt.QPushButton("Reset")
    self.resetTrajectoryButton.toolTip = "Start over: clears the plan and the needle model. Does not move the robot."
    self.resetTrajectoryButton.setStyleSheet(RED_BUTTON_STYLE)
    self.resetTrajectoryButton.connect('clicked()', lambda: self.logic.callTrajectory("reset"))
    insertionLayout.addWidget(self.resetTrajectoryButton)

    # Status: from /trajcontrol/status. Positions in the robot frame: x horizontal, y insertion, z vertical.
    trajectoryStatusGroupBox = ctk.ctkCollapsibleGroupBox()
    trajectoryStatusGroupBox.title = "Status"
    trajectoryStatusGroupBox.collapsed = False
    trajectoryLayout.addWidget(trajectoryStatusGroupBox)
    trajectoryStatusLayout = qt.QFormLayout(trajectoryStatusGroupBox)
    self.trajectoryConnectionLabel = qt.QLabel("Add the robot to connect")
    self.trajectoryConnectionLabel.wordWrap = True
    trajectoryStatusLayout.addRow("trajcontrol: ", self.trajectoryConnectionLabel)
    self.trajectoryStateLabel = qt.QLabel("—")
    trajectoryStatusLayout.addRow("Insertion State: ", self.trajectoryStateLabel)
    self.trajectoryMessageLabel = qt.QLabel("—")
    self.trajectoryMessageLabel.wordWrap = True
    trajectoryStatusLayout.addRow("Message: ", self.trajectoryMessageLabel)
    self.trajectoryRobotLabel = qt.QLabel("—")
    trajectoryStatusLayout.addRow("Robot: ", self.trajectoryRobotLabel)
    self.trajectoryStepLabel = qt.QLabel("—")
    trajectoryStatusLayout.addRow("Step: ", self.trajectoryStepLabel)
    self.trajectoryPositionLabel = qt.QLabel("—")
    self.trajectoryPositionLabel.toolTip = "Needle guide position before the latest step, in the robot frame (x horizontal, y insertion, z vertical)"
    trajectoryStatusLayout.addRow("Robot Position: ", self.trajectoryPositionLabel)
    self.trajectoryTipLabel = qt.QLabel("—")
    self.trajectoryTipLabel.toolTip = "Needle tip the latest step was computed from (the final tip once finished), in the robot frame"
    trajectoryStatusLayout.addRow("Tip: ", self.trajectoryTipLabel)
    self.trajectoryTipErrorLabel = qt.QLabel("—")
    self.trajectoryTipErrorLabel.toolTip = "Tip - target, in the robot frame, and the tip angles (the goal angles are 0)"
    trajectoryStatusLayout.addRow("Tip Error: ", self.trajectoryTipErrorLabel)
    self.trajectoryCorrectionLabel = qt.QLabel("—")
    self.trajectoryCorrectionLabel.toolTip = ("Lateral correction of the latest step: commanded - current needle guide position. "
                                              "Limited to the safety range around the skin entry.")
    trajectoryStatusLayout.addRow("Correction: ", self.trajectoryCorrectionLabel)
    self.trajectoryPredictionLabel = qt.QLabel("—")
    self.trajectoryPredictionLabel.toolTip = "Tip error at the end of the controller's horizon that the latest correction aims for"
    trajectoryStatusLayout.addRow("Expected Final Error: ", self.trajectoryPredictionLabel)
    self.nextCorrectionLabel = qt.QLabel("—")
    self.nextCorrectionLabel.toolTip = ("Lateral correction that the next Step would make, recomputed from the latest needle tip. "
                                        "The first step is a straight push.")
    trajectoryStatusLayout.addRow("Next Correction: ", self.nextCorrectionLabel)

    # Display: an arrow for the next step's correction
    correctionDisplayGroupBox = qt.QGroupBox("Display")
    trajectoryLayout.addWidget(correctionDisplayGroupBox)
    correctionDisplayGroupLayout = qt.QVBoxLayout(correctionDisplayGroupBox)
    correctionDisplayLayout = qt.QHBoxLayout()
    correctionDisplayGroupLayout.addLayout(correctionDisplayLayout)
    self.showCorrectionArrowCheckBox = qt.QCheckBox("Show Next Correction Arrow")
    self.showCorrectionArrowCheckBox.checked = True
    self.showCorrectionArrowCheckBox.toolTip = ("Arrow on the needle at the skin entry depth, in the direction the next step "
                                                "moves the needle guide sideways (red at the safety limit). Hidden while the robot "
                                                "moves and when the next step has no correction.")
    correctionDisplayLayout.addWidget(self.showCorrectionArrowCheckBox)
    correctionDisplayLayout.addWidget(qt.QLabel("Arrow Scale:"))
    self.correctionArrowScaleBox = qt.QDoubleSpinBox()
    self.correctionArrowScaleBox.decimals = 1
    self.correctionArrowScaleBox.minimum = 1.0
    self.correctionArrowScaleBox.maximum = 50.0
    self.correctionArrowScaleBox.value = DEFAULT_CORRECTION_ARROW_SCALE
    self.correctionArrowScaleBox.suffix = " ×"
    self.correctionArrowScaleBox.toolTip = "Arrow length per mm of correction (corrections are a few mm at most)"
    correctionDisplayLayout.addWidget(self.correctionArrowScaleBox)
    self.showGhostCheckBox = qt.QCheckBox("Show Last Step")
    self.showGhostCheckBox.checked = True
    self.showGhostCheckBox.toolTip = ("A faint copy of the sensed needle shape just before the latest step (its hub end is where "
                                      "the needle guide was) and a faint arrow for the step's correction, from it toward the needle "
                                      "now (Arrow Scale applies). A step inserts and corrects in one move, from the shape before "
                                      "it. Needs the Sensorized Needle shape; cleared when the insertion is reset.")
    correctionDisplayGroupLayout.addWidget(self.showGhostCheckBox)

    # Refreshes the planning points, the status and continuous stepping
    self.trajectoryTimer = qt.QTimer()
    self.trajectoryTimer.setInterval(100)
    self.trajectoryTimer.connect('timeout()', self.onTrajectoryTick)
    self.trajectoryTimer.start()
    # -------------------------------------- ----------  --------------------------------------

    # ---------------------------------------- Control Panel UI ----------------------------------------
    # Same controls as the SmartTemplate rqt GUI (smart_template_cpp/src/smart_template_gui.py)
    self.controlCollapsibleButton = ctk.ctkCollapsibleButton()
    self.controlCollapsibleButton.text = "Control Panel"
    self.controlCollapsibleButton.collapsed = False
    self.layout.addWidget(self.controlCollapsibleButton)
    controlLayout = qt.QVBoxLayout(self.controlCollapsibleButton)

    self.controlStatusLabel = qt.QLabel("Add the robot to connect")
    self.controlStatusLabel.wordWrap = True
    controlLayout.addWidget(self.controlStatusLabel)

    # Everything below is enabled only while the robot's action server and command service are available
    self.controlFrame = qt.QFrame()
    self.controlFrame.enabled = False
    controlLayout.addWidget(self.controlFrame)
    controlFrameLayout = qt.QVBoxLayout(self.controlFrame)
    controlFrameLayout.setContentsMargins(0, 0, 0, 0)

    # One section per joint: slider between its limits, current and desired positions
    self.jointSliders = {}
    self.jointMinLabels = {}
    self.jointMaxLabels = {}
    self.currentJointBoxes = {}
    self.desiredJointBoxes = {}
    for joint in CONTROL_JOINTS:
      jointLabel = qt.QLabel(joint.replace("_joint", "").capitalize())
      jointLabel.setStyleSheet("font-weight: bold")
      controlFrameLayout.addWidget(jointLabel)

      slider = qt.QSlider(qt.Qt.Horizontal)
      slider.enabled = False
      slider.toolTip = "Current position feedback. Use Desired and Send, or the step buttons, to move."
      self.jointMinLabels[joint] = qt.QLabel("—")
      self.jointMaxLabels[joint] = qt.QLabel("—")
      sliderLayout = qt.QHBoxLayout()
      sliderLayout.addWidget(self.jointMinLabels[joint])
      sliderLayout.addWidget(slider)
      sliderLayout.addWidget(self.jointMaxLabels[joint])
      controlFrameLayout.addLayout(sliderLayout)

      currentBox = qt.QLineEdit("0.0")
      currentBox.setReadOnly(True)
      currentBox.setStyleSheet("background: transparent; border: none;")
      desiredBox = qt.QLineEdit("0.0")
      valueLayout = qt.QHBoxLayout()
      valueLayout.addWidget(qt.QLabel("Current [mm]:"))
      valueLayout.addWidget(currentBox)
      valueLayout.addWidget(qt.QLabel("Desired [mm]:"))
      valueLayout.addWidget(desiredBox)
      controlFrameLayout.addLayout(valueLayout)

      separatorLine = qt.QFrame()
      separatorLine.setFrameShape(qt.QFrame.HLine)
      separatorLine.setFrameShadow(qt.QFrame.Sunken)
      controlFrameLayout.addWidget(separatorLine)

      self.jointSliders[joint] = slider
      self.currentJointBoxes[joint] = currentBox
      self.desiredJointBoxes[joint] = desiredBox

    self.sendButton = qt.QPushButton("Send")
    self.sendButton.toolTip = "Move to the desired positions"
    self.sendButton.connect('clicked()', self.onSendDesiredJoints)
    controlFrameLayout.addWidget(self.sendButton)

    sendSeparatorLine = qt.QFrame()
    sendSeparatorLine.setFrameShape(qt.QFrame.HLine)
    sendSeparatorLine.setFrameShadow(qt.QFrame.Sunken)
    controlFrameLayout.addWidget(sendSeparatorLine)

    # RETRACT and HOME
    retractHomeLayout = qt.QHBoxLayout()
    self.retractButton = qt.QPushButton("RETRACT")
    self.retractButton.toolTip = "Retract the needle: insertion to 0, other joints stay"
    self.retractButton.connect('clicked()', lambda: self.onRobotCommand("RETRACT"))
    retractHomeLayout.addWidget(self.retractButton)
    self.homeButton = qt.QPushButton("HOME")
    self.homeButton.toolTip = "Move all joints to 0"
    self.homeButton.connect('clicked()', lambda: self.onRobotCommand("HOME"))
    retractHomeLayout.addWidget(self.homeButton)
    controlFrameLayout.addLayout(retractHomeLayout)

    # Arrows in a cross: up/down moves the vertical joint, left/right the horizontal joint.
    # + and - beside them move the insertion joint.
    self.upButton = qt.QPushButton("↑")
    self.leftButton = qt.QPushButton("←")
    self.rightButton = qt.QPushButton("→")
    self.downButton = qt.QPushButton("↓")
    self.plusButton = qt.QPushButton("+")
    self.minusButton = qt.QPushButton("-")
    motionFont = qt.QFont()
    motionFont.setPointSize(18)
    motionFont.setBold(True)
    for button in [self.upButton, self.leftButton, self.rightButton, self.downButton, self.plusButton, self.minusButton]:
      button.setFixedSize(50, 50)
      button.setFont(motionFont)
      button.setStyleSheet(BLUE_BUTTON_STYLE)
    self.upButton.connect('clicked()', lambda: self.onStepMotion("UP"))
    self.leftButton.connect('clicked()', lambda: self.onStepMotion("LEFT"))
    self.rightButton.connect('clicked()', lambda: self.onStepMotion("RIGHT"))
    self.downButton.connect('clicked()', lambda: self.onStepMotion("DOWN"))
    self.plusButton.connect('clicked()', lambda: self.onStepMotion("+"))
    self.minusButton.connect('clicked()', lambda: self.onStepMotion("-"))

    # Step sizes, beside the + and - buttons
    stepLayout = qt.QFormLayout()
    stepLayout.addRow(qt.QLabel("Step [mm]"))
    self.upDownStepBox = qt.QLineEdit("1.0")
    self.upDownStepBox.setFixedWidth(50)
    self.upDownStepBox.toolTip = "Distance the vertical joint moves per ↑ / ↓ click [mm]"
    stepLayout.addRow("Up/Down: ", self.upDownStepBox)
    self.leftRightStepBox = qt.QLineEdit("1.0")
    self.leftRightStepBox.setFixedWidth(50)
    self.leftRightStepBox.toolTip = "Distance the horizontal joint moves per ← / → click [mm]"
    stepLayout.addRow("Left/Right: ", self.leftRightStepBox)
    self.insertionStepBox = qt.QLineEdit("5.0")
    self.insertionStepBox.setFixedWidth(50)
    self.insertionStepBox.toolTip = "Distance the insertion joint moves per + / - click [mm]"
    stepLayout.addRow("Insertion: ", self.insertionStepBox)

    motionLayout = qt.QGridLayout()
    motionLayout.setAlignment(qt.Qt.AlignCenter)
    motionLayout.addWidget(self.upButton, 0, 1)
    motionLayout.addWidget(self.leftButton, 1, 0)
    motionLayout.addWidget(self.rightButton, 1, 2)
    motionLayout.addWidget(self.downButton, 2, 1)
    motionLayout.setColumnMinimumWidth(3, 20)  # gap between the cross and + / -
    motionLayout.addWidget(self.plusButton, 0, 4)
    motionLayout.addWidget(self.minusButton, 2, 4)
    motionLayout.setColumnMinimumWidth(5, 20)  # gap between + / - and the step sizes
    motionLayout.addLayout(stepLayout, 0, 6, 3, 1, qt.Qt.AlignVCenter)
    controlFrameLayout.addLayout(motionLayout)

    self.debuggerGroupBox = ctk.ctkCollapsibleGroupBox()
    self.debuggerGroupBox.title = "Debugger"
    self.debuggerGroupBox.collapsed = True
    debuggerLayout = qt.QVBoxLayout(self.debuggerGroupBox)
    self.messageBox = qt.QTextEdit()
    self.messageBox.setReadOnly(True)
    self.messageBox.setMinimumHeight(120)
    debuggerLayout.addWidget(self.messageBox)
    controlFrameLayout.addWidget(self.debuggerGroupBox)

    # ABORT and RESUME
    abortResumeLayout = qt.QHBoxLayout()
    self.abortButton = qt.QPushButton("ABORT")
    self.abortButton.toolTip = "Stop the robot. Moves are rejected until RESUME."
    self.abortButton.setStyleSheet(RED_BUTTON_STYLE)
    self.abortButton.connect('clicked()', lambda: self.onRobotCommand("ABORT"))
    abortResumeLayout.addWidget(self.abortButton)
    self.resumeButton = qt.QPushButton("RESUME")
    self.resumeButton.toolTip = "Allow moves again after ABORT"
    self.resumeButton.setStyleSheet(GREEN_BUTTON_STYLE)
    self.resumeButton.connect('clicked()', lambda: self.onRobotCommand("RESUME"))
    abortResumeLayout.addWidget(self.resumeButton)
    controlFrameLayout.addLayout(abortResumeLayout)

    # Disabled while a move is in progress
    self.moveButtons = [self.sendButton, self.upButton, self.downButton, self.leftButton, self.rightButton, self.plusButton, self.minusButton]

    # Spins the control ROS node and refreshes the panel
    self.controlTimer = qt.QTimer()
    self.controlTimer.setInterval(10)
    self.controlTimer.connect('timeout()', self.onControlTick)
    # -------------------------------------- ----------  --------------------------------------

    # Add vertical spacer
    self.layout.addStretch(1)

    self.closeObserver = slicer.mrmlScene.AddObserver(slicer.mrmlScene.StartCloseEvent, self.onSceneStartClose)

    # After a module reload the robot may already be in the scene
    self.updateRobotStatus()
    if self.logic.robotNode() is not None:
      self.startControl()

  def onSceneStartClose(self, caller, event):
    self.stopRobotDiscovery()
    self.robotColoringTimer.stop()
    self.publishTimer.stop()
    self.trajectoryTimer.stop()
    self.stopControl()
    self.stopNeedle()
    self.setManualRegistrationTransform(None)
    # The scene is still closing here; continue once it is done
    qt.QTimer.singleShot(0, self.onSceneClosed)

  def onSceneClosed(self):
    self.updateRobotStatus()
    self.validRegistration = False
    self.validRegistrationLabel.text = ""
    self.validRegistrationLabel.setStyleSheet("")
    self.setFlipZFrameChecked(False)
    self.setManualRegistrationTransform(self.registrationLogic.getZFrameTransformNode())
    self.updateZFramePose()  # recreates zframe_pose
    self.setStatus(self.publishStatusLabel, "Not published", "idle")
    self.sentPlan = None
    self.trajectoryTimer.start()

  # ----------------------------------------- Registration -----------------------------------------

  def onRegister(self):
    inputVolume = self.zFrameVolumeSelector.currentNode()
    if not inputVolume:
      slicer.util.errorDisplay("Select the Z-frame image first.", windowTitle="Registration")
      return

    # Parameters from the Automatic Registration Parameters box
    self.registrationLogic.thresholdPercentage = self.thresholdSliderWidget.value
    self.registrationLogic.fiducialSizeMinimum = self.fiducialSizeSliderWidget.minimumValue
    self.registrationLogic.fiducialSizeMaximum = self.fiducialSizeSliderWidget.maximumValue
    self.registrationLogic.borderMargin = self.borderMarginSliderWidget.value
    self.registrationLogic.removeOrientation = self.removeOrientationCheckBox.isChecked()
    self.registrationLogic.removeBorderIslands = self.removeBorderIslandsCheckBox.isChecked()
    self.registrationLogic.repairFiducials = self.repairFiducialImageCheckBox.isChecked()
    self.registrationLogic.retryFailed = self.retryFailedRegistrationCheckBox.isChecked()

    slicer.app.setOverrideCursor(qt.Qt.WaitCursor)
    try:
      result, outputTransform = self.registrationLogic.register(inputVolume, self.zframeConfigSelector.currentIndex)
    except Exception as error:
      slicer.util.errorDisplay(str(error), windowTitle="Registration")
      return
    finally:
      slicer.app.restoreOverrideCursor()

    # The retries change the threshold; show the one that was used last
    self.thresholdSliderWidget.value = self.registrationLogic.thresholdPercentage

    # The registration result is unflipped
    if self.flipZFrameCheckBox.checked:
      self.registrationLogic.flipZFrame(outputTransform, self.zframeConfigSelector.currentIndex)

    if result:
      self.onRegistrationSuccess(inputVolume)
    else:
      self.onRegistrationFailure(inputVolume)

  def onRegistrationSuccess(self, inputVolume):
    print("Registration Successful")
    self.registrationLogic.focusSliceWindowsOnVolume(inputVolume)
    self.validRegistration = True
    self.validRegistrationLabel.text = "Registration Successful"
    self.validRegistrationLabel.setStyleSheet("QLabel {background-color: #1A9A30}")

    self.registrationLogic.displayRegistrationVolume()

  def onRegistrationFailure(self, inputVolume):
    print("Registration Failure")
    self.manualRegistrationGroupBox.collapsed = False
    self.registrationLogic.focusSliceWindowsOnVolume(inputVolume)
    self.validRegistration = False
    self.validRegistrationLabel.text = "Registration Failed"
    self.validRegistrationLabel.setStyleSheet("QLabel {background-color: #660000}")

  def onUseManualRegistration(self):
    print("Manual Registration Accepted")
    self.validRegistration = True
    self.validRegistrationLabel.text = "Manual Registration"
    self.validRegistrationLabel.setStyleSheet("QLabel {background-color: #8fce00}")

  def onZFrameConfigChanged(self):
    flipAxis = self.registrationLogic.getZFrameFlipAxis(self.zframeConfigSelector.currentIndex)
    self.flipZFrameCheckBox.enabled = flipAxis is not None
    if flipAxis is not None:
      self.flipZFrameCheckBox.toolTip = (f"This Z-frame looks the same after a 180° rotation about its {flipAxis} axis, "
                                         "so the registration can find either direction. Check to use the other one.")
    else:
      self.flipZFrameCheckBox.toolTip = "This Z-frame has only one direction that fits the image."

  def onFlipZFrame(self, checked):
    transformNode = self.registrationLogic.getZFrameTransformNode()
    try:
      self.registrationLogic.flipZFrame(transformNode, self.zframeConfigSelector.currentIndex)
    except Exception as error:
      slicer.util.errorDisplay(str(error), windowTitle="Registration")

  def setFlipZFrameChecked(self, checked):
    # Without flipping the transform
    wasBlocked = self.flipZFrameCheckBox.blockSignals(True)
    self.flipZFrameCheckBox.checked = checked
    self.flipZFrameCheckBox.blockSignals(wasBlocked)

  def onIdentity(self):
    transformNode = self.registrationLogic.getZFrameTransformNode()
    self.registrationLogic.setIdentity(transformNode)
    self.setFlipZFrameChecked(False)
    self.setManualRegistrationTransform(None)
    self.manualRegistrationTransformSliders.reset()
    self.manualRegistrationRotationSliders.reset()
    self.setManualRegistrationTransform(transformNode)

  def setManualRegistrationTransform(self, transformNode):
    self.manualRegistrationTransformSliders.setMRMLTransformNode(transformNode)
    self.manualRegistrationRotationSliders.setMRMLTransformNode(transformNode)

  def updateZFramePose(self):
    # zframe_pose from the robot description, once the robot is added
    self.zframePose = None
    if self.logic.robotDescription:
      try:
        self.zframePose = Registration.parseRobotDescriptionZFramePose(self.logic.robotDescription)
      except Exception as error:
        self.setStatus(self.zframePoseLabel, f"Failed to read zframe_pose from {ROBOT_DESCRIPTION_PARAMETER}: {error}", "error")
        return
      if self.zframePose is None:
        self.setStatus(self.zframePoseLabel, f"{ROBOT_DESCRIPTION_PARAMETER} has no zframe_pose.", "error")
        return
    if self.zframePose is None:
      self.setStatus(self.zframePoseLabel, f"Add the robot to read zframe_pose from {ROBOT_DESCRIPTION_PARAMETER}", "idle")
      return

    zframePoseNode = self.registrationLogic.setZFramePose(self.zframePose)
    self.logic.attachRobotToTransform(zframePoseNode)
    position = ", ".join(f"{1000*self.zframePose[i][3]:.1f}" for i in range(3))
    self.setStatus(self.zframePoseLabel, f"From {ROBOT_DESCRIPTION_PARAMETER}, position ({position}) mm", "ok")

  def onPublishRegistration(self):
    if not self.validRegistration:
      slicer.util.errorDisplay("Register the Z-frame first, or accept a manual registration.", windowTitle="Publish Registration")
      return
    if self.zframePose is None:
      slicer.util.errorDisplay(f"Add the robot first: the Z-frame pose on the robot comes from {ROBOT_DESCRIPTION_PARAMETER}.",
                               windowTitle="Publish Registration")
      return

    self.publishedMatrix = self.registrationLogic.getRobotToRASMatrix()
    try:
      self.logic.publishRegistration(self.publishedMatrix)
    except Exception as error:
      self.setStatus(self.publishStatusLabel, str(error).split("\n")[0], "error")
      slicer.util.errorDisplay(str(error), windowTitle="Publish Registration")
      return
    self.setStatus(self.publishStatusLabel, f"Published on {WORLD_POSE_TOPIC}, waiting for TF {WORLD_FRAME} -> {ROBOT_BASE_FRAME}…", "busy")
    self.publishDeadline = time.monotonic() + PUBLISH_CONFIRM_TIMEOUT_S
    self.publishRetryTime = time.monotonic() + PUBLISH_RETRY_INTERVAL_S
    self.publishTimer.start()

  def onPublishTick(self):
    # The first message can be lost while ROS discovery matches the new publisher, so publish again until TF shows it
    if self.logic.isRegistrationPublished(self.publishedMatrix):
      self.publishTimer.stop()
      self.setStatus(self.publishStatusLabel, f"Published. TF {WORLD_FRAME} -> {ROBOT_BASE_FRAME} is the registration.", "ok")
      return
    if time.monotonic() > self.publishDeadline:
      self.publishTimer.stop()
      self.setStatus(self.publishStatusLabel,
                     f"No TF {WORLD_FRAME} -> {ROBOT_BASE_FRAME} update within {PUBLISH_CONFIRM_TIMEOUT_S:.0f} s. "
                     "Is world_pose_listener (robot.launch.py) running? It applies only the first registration "
                     "it receives, so restart the robot to publish a different one.", "error")
      return
    if time.monotonic() > self.publishRetryTime:
      self.publishRetryTime = time.monotonic() + PUBLISH_RETRY_INTERVAL_S
      self.logic.publishRegistration(self.publishedMatrix)

  # ------------------------------------- Robot Initialization -------------------------------------

  def onAddRobot(self):
    try:
      self.logic.startRobotDiscovery()
    except Exception as error:
      self.showRobotError(str(error))
      return

    self.addRobotButton.enabled = False
    self.setStatus(self.robotStatusLabel, f"Looking for {ROBOT_STATE_PUBLISHER}…", "busy")
    self.robotDiscoveryDeadline = time.monotonic() + ROBOT_DISCOVERY_TIMEOUT_S
    self.robotDiscoveryTimer.start()

  def onRobotDiscoveryTick(self):
    running = self.logic.isRobotRunning()
    if not running and time.monotonic() < self.robotDiscoveryDeadline:
      # Keep waiting for ROS discovery
      return

    self.stopRobotDiscovery()
    if not running:
      self.showRobotError(
        f"The robot is not running: no response from {ROBOT_STATE_PUBLISHER} within {ROBOT_DISCOVERY_TIMEOUT_S:.0f} s.\n\n"
        "Start the robot first, for example:\n"
        "    ros2 launch smart_template_cpp robot.launch.py\n\n"
        "If it is already running, check that Slicer and the robot use the same ROS_DOMAIN_ID.")
      return

    try:
      self.logic.addRobot()
    except Exception as error:
      self.showRobotError(str(error))
      return
    self.setStatus(self.robotStatusLabel, f'Robot "{ROBOT_NAME}" added from {ROBOT_STATE_PUBLISHER}.', "ok")
    self.robotModelCount = 0
    self.robotModelCountStableTicks = 0
    self.robotColoringDeadline = time.monotonic() + ROBOT_COLORING_TIMEOUT_S
    self.robotColoringTimer.start()
    self.startControl()

  def onRobotColoringTick(self):
    # Recolor until the number of link models has stopped changing for 1 s
    count = self.logic.colorRobotModels()
    if self.zframePose is not None:
      self.logic.attachRobotToTransform(self.registrationLogic.getZFramePoseTransformNode())
    if count > 0 and count == self.robotModelCount:
      self.robotModelCountStableTicks += 1
    else:
      self.robotModelCountStableTicks = 0
    self.robotModelCount = count
    if self.robotModelCountStableTicks >= 4 or time.monotonic() > self.robotColoringDeadline:
      self.robotColoringTimer.stop()

  def stopRobotDiscovery(self):
    self.robotDiscoveryTimer.stop()
    self.logic.stopRobotDiscovery()
    self.addRobotButton.enabled = True

  def updateRobotStatus(self):
    if self.logic.robotNode() is not None:
      self.setStatus(self.robotStatusLabel, f'Robot "{ROBOT_NAME}" is loaded.', "ok")
    else:
      self.setStatus(self.robotStatusLabel, "Robot not loaded", "idle")

  def showRobotError(self, message):
    self.setStatus(self.robotStatusLabel, message.split("\n")[0], "error")
    slicer.util.errorDisplay(message, windowTitle="Robot Initialization")

  def setStatus(self, label, text, state):
    # state: idle, busy, ok or error (see STATUS_COLORS)
    color = STATUS_COLORS[state]
    styleSheet = f"color: {color}" if color else ""
    if label.text != text:
      label.text = text
    if label.styleSheet != styleSheet:
      label.setStyleSheet(styleSheet)

  # ----------------------------------------- Control Panel -----------------------------------------

  def startControl(self):
    try:
      self.logic.startControl()
    except Exception as error:
      self.setStatus(self.controlStatusLabel, str(error).split("\n")[0], "error")
      slicer.util.errorDisplay(str(error), windowTitle="Control Panel")
      return
    self.appliedJointLimits = None
    self.lastJointStateCount = 0
    self.controlTimer.start()

  def stopControl(self):
    self.autoStepButton.checked = False
    self.controlTimer.stop()
    self.logic.stopControl()
    self.controlFrame.enabled = False
    self.setStatus(self.controlStatusLabel, "Add the robot to connect", "idle")

  def onControlTick(self):
    self.logic.spinControl()

    # Joint limits arrive once, with the robot description
    if self.logic.jointLimits is not self.appliedJointLimits:
      self.appliedJointLimits = self.logic.jointLimits
      for joint, limits in self.appliedJointLimits.items():
        if joint in self.jointSliders:
          self.jointSliders[joint].minimum = int(limits["min"])
          self.jointSliders[joint].maximum = int(limits["max"])
          self.jointMinLabels[joint].text = f"{limits['min']}"
          self.jointMaxLabels[joint].text = f"{limits['max']}"

    # The robot description also holds the Z-frame config the robot was launched with
    if self.logic.robotDescription is not self.appliedRobotDescription:
      self.appliedRobotDescription = self.logic.robotDescription
      self.updateZFramePose()

    # Current positions from /joint_states
    if self.logic.jointStateCount != self.lastJointStateCount:
      self.lastJointStateCount = self.logic.jointStateCount
      for joint, value in self.logic.currentJointValues.items():
        slider = self.jointSliders[joint]
        slider.value = max(min(int(value), slider.maximum), slider.minimum)
        self.currentJointBoxes[joint].text = f"{value:.2f}"

    for timestamp, level, text in self.logic.takeControlMessages():
      prefix = {"warning": '<span style="color: red;">Warning:</span> ',
                "error": '<span style="color: red;">Error:</span> '}.get(level, "")
      self.messageBox.append(f"{timestamp} {prefix}{text}")

    state, status = self.logic.getControlStatus()
    self.controlFrame.enabled = state in ["connected", "moving"]
    # One move at a time: the move buttons wait for the robot's result for the current move
    for button in self.moveButtons:
      button.enabled = state == "connected"
    self.setStatus(self.controlStatusLabel, status, {"disconnected": "idle", "waiting": "busy", "connected": "ok", "moving": "busy"}[state])

  def onSendDesiredJoints(self):
    desiredJointValues = {}
    for joint in CONTROL_JOINTS:
      try:
        desiredJointValues[joint] = float(self.desiredJointBoxes[joint].text)
      except ValueError:
        self.logic.addControlMessage("warning", f"Invalid input for {joint}. Please enter a numeric value.")
        return
    self.logic.sendMove(desiredJointValues)

  def onStepMotion(self, direction):
    # direction: (step size box, joint, sign)
    steps = {"UP": (self.upDownStepBox, "vertical_joint", 1),
             "DOWN": (self.upDownStepBox, "vertical_joint", -1),
             "LEFT": (self.leftRightStepBox, "horizontal_joint", -1),
             "RIGHT": (self.leftRightStepBox, "horizontal_joint", 1),
             "+": (self.insertionStepBox, "insertion_joint", 1),
             "-": (self.insertionStepBox, "insertion_joint", -1)}
    stepBox, joint, sign = steps[direction]
    try:
      stepSize = float(stepBox.text)
    except ValueError:
      self.logic.addControlMessage("warning", "Invalid step size value")
      return

    # Desired = current, with the step added to one joint
    desiredJointValues = dict(self.logic.currentJointValues)
    desiredJointValues[joint] += sign * stepSize
    self.logic.sendMove(desiredJointValues)

  def onRobotCommand(self, command):
    self.logic.sendCommand(command)

  # -------------------------------------- Sensorized Needle --------------------------------------

  def onToggleNeedle(self):
    if self.logic.subscriber is not None:
      self.stopNeedle()
      return

    try:
      self.logic.start(self.shapeTopicBox.text, self.expectedFrameBox.text,
                       NEEDLE_SHAPE_UNITS[self.shapeUnitsSelector.currentText])
    except Exception as error:
      self.setStatus(self.needleStatusLabel, str(error), "error")
      return

    self.startNeedleButton.text = "Stop"
    self.shapeTopicBox.enabled = False
    self.expectedFrameBox.enabled = False
    self.shapeUnitsSelector.enabled = False
    self.needleUpdateTimer.start()

  def onNeedleUpdateTick(self):
    try:
      state, status = self.logic.poll()
      self.setStatus(self.needleStatusLabel, status, state)
      if self.logic.metadata:
        data = self.logic.metadata
        tipText = "%.2f, %.2f, %.2f mm in %s" % (*data["tip_local_mm"], data["frame"])
        if data["tip_ras_mm"] is not None:
          tipText += "\n%.2f, %.2f, %.2f mm in RAS" % tuple(data["tip_ras_mm"])
        self.needleTipLabel.text = tipText + "\nStamp: %s" % data["stamp"]
    except Exception as error:
      self.setStatus(self.needleStatusLabel, str(error), "error")

  def stopNeedle(self):
    self.needleUpdateTimer.stop()
    self.logic.stop()
    self.startNeedleButton.text = "Start"
    self.shapeTopicBox.enabled = True
    self.expectedFrameBox.enabled = True
    self.shapeUnitsSelector.enabled = True
    self.setStatus(self.needleStatusLabel, "Stopped", "idle")
    self.needleTipLabel.text = "—"

  def onSaveSnapshot(self):
    try:
      self.logic.snapshot()
    except Exception as error:
      slicer.util.errorDisplay(str(error))

  # ------------------------------- Trajectory Planning and Control -------------------------------

  def onPlacePlanPoint(self, name):
    # Replace the point: remove it, then place one in the next click in a view
    node = self.logic.getPlanPointNode(name, create=True)
    node.RemoveAllControlPoints()
    selectionNode = slicer.app.applicationLogic().GetSelectionNode()
    selectionNode.SetReferenceActivePlaceNodeClassName("vtkMRMLMarkupsFiducialNode")
    selectionNode.SetActivePlaceNodeID(node.GetID())
    interactionNode = slicer.app.applicationLogic().GetInteractionNode()
    interactionNode.SetPlaceModePersistence(0)
    interactionNode.SetCurrentInteractionMode(interactionNode.Place)

  def onSendPlan(self):
    skinEntry = self.logic.getPlanPoint(SKIN_ENTRY_NODE_NAME)
    target = self.logic.getPlanPoint(TARGET_NODE_NAME)
    if skinEntry is None or target is None:
      return
    try:
      self.logic.sendPlan(skinEntry, target)
    except Exception as error:
      slicer.util.errorDisplay(str(error), windowTitle="Trajectory Planning and Control")
      return
    self.sentPlan = (skinEntry, target)

  def onAutoStepToggled(self, checked):
    self.autoStepButton.text = "Stop Stepping" if checked else "Step Continuously"
    if checked:
      # First step now. Errors before this do not stop it, only new ones.
      self.nextAutoStepTime = time.monotonic()
      self.autoStepStatusCount = self.logic.trajectoryStatusCount
      self.autoStepResponseCount = self.logic.trajectoryFailureCount
      self.setStatus(self.autoStepStatusLabel, "Stepping continuously", "busy")
    else:
      self.setStatus(self.autoStepStatusLabel, "Stopped", "idle")  # stopAutoStep then gives the reason

  def stopAutoStep(self, reason, state):
    self.autoStepButton.checked = False
    self.setStatus(self.autoStepStatusLabel, reason, state)

  def onTrajectoryTick(self):
    self.updatePlanPoints()

    connection, connectionText = self.logic.getTrajectoryConnection()
    self.setStatus(self.trajectoryConnectionLabel, connectionText,
                   {"disconnected": "idle", "waiting": "busy", "connected": "ok", "error": "error"}[connection])
    connected = connection == "connected"
    status = self.logic.trajectoryStatus if connected else None
    self.updateTrajectoryStatus(status)

    state = status.state if status is not None else ""
    busy = (status is not None and status.robot_busy) or self.logic.trajectoryCallPending is not None
    planPlaced = self.logic.getPlanPoint(SKIN_ENTRY_NODE_NAME) is not None and self.logic.getPlanPoint(TARGET_NODE_NAME) is not None
    autoStepping = self.autoStepButton.checked
    self.sendPlanButton.enabled = connected and planPlaced and state in PLAN_STATES
    self.lineUpButton.enabled = connected and not busy and state in LINE_UP_STATES
    self.advanceButton.enabled = connected and not busy and state in ADVANCE_STATES
    self.stepButton.enabled = connected and not busy and not autoStepping and state in STEP_STATES
    self.autoStepButton.enabled = autoStepping or (connected and not busy and state in STEP_STATES)
    self.resetTrajectoryButton.enabled = connected and not busy and not autoStepping

    self.logic.updateCorrectionArrow(status if self.showCorrectionArrowCheckBox.checked else None,
                                     self.correctionArrowScaleBox.value)
    self.logic.updateShapeGhost(status, self.showGhostCheckBox.checked, self.correctionArrowScaleBox.value)

    if autoStepping:
      self.autoStep(connected, status, busy)
    elif state == "no_plan":
      self.setStatus(self.autoStepStatusLabel, "", "idle")  # from an earlier insertion

  def autoStep(self, connected, status, busy):
    # Continuous stepping: a step every step period, while trajcontrol allows steps
    if not connected or status is None:
      self.stopAutoStep("Stopped: lost the connection to trajcontrol", "error")
      return
    if self.logic.trajectoryFailureCount > self.autoStepResponseCount:
      self.stopAutoStep("Stopped: " + self.logic.lastTrajectoryResponse, "error")
      return
    if self.logic.trajectoryStatusCount > self.autoStepStatusCount and status.message_is_error:
      self.stopAutoStep("Stopped: " + status.message, "error")
      return
    if status.state == "finished":
      self.stopAutoStep("Insertion finished", "ok")
      return
    if status.state not in STEP_STATES + ["stepping"]:
      self.stopAutoStep(f"Stopped: steps are not possible in state {status.state}", "error")
      return
    if busy or status.state not in STEP_STATES:
      self.setStatus(self.autoStepStatusLabel, "Stepping continuously", "busy")
      return
    remaining = self.nextAutoStepTime - time.monotonic()
    if remaining > 0.0:
      self.setStatus(self.autoStepStatusLabel, f"Next step in {math.ceil(remaining)} s", "busy")
      return
    self.nextAutoStepTime = time.monotonic() + self.stepPeriodBox.value
    self.logic.callTrajectory("step")

  def updatePlanPoints(self):
    points = {}
    for name, label in [(SKIN_ENTRY_NODE_NAME, self.skinEntryLabel), (TARGET_NODE_NAME, self.targetLabel)]:
      points[name] = self.logic.getPlanPoint(name)
      text = "Not placed" if points[name] is None else "R %.1f, A %.1f, S %.1f mm" % tuple(points[name])
      if label.text != text:
        label.text = text

    status = self.logic.trajectoryStatus
    if self.sentPlan is None or status is None or status.state == "no_plan":
      self.setStatus(self.planSentLabel, "Not sent", "idle")
    elif any(point is None or max(abs(a - b) for a, b in zip(point, sent)) > 0.01
             for point, sent in zip([points[SKIN_ENTRY_NODE_NAME], points[TARGET_NODE_NAME]], self.sentPlan)):
      self.setStatus(self.planSentLabel, "Points changed since sent", "busy")
    else:
      self.setStatus(self.planSentLabel, "Sent", "ok")

  def updateTrajectoryStatus(self, status):
    labels = [self.trajectoryStateLabel, self.trajectoryMessageLabel, self.trajectoryRobotLabel, self.trajectoryStepLabel,
              self.trajectoryPositionLabel, self.trajectoryTipLabel, self.trajectoryTipErrorLabel,
              self.trajectoryCorrectionLabel, self.trajectoryPredictionLabel, self.nextCorrectionLabel]
    if status is None:
      for label in labels:
        self.setStatus(label, "—", "idle")
      return

    def mm(vector):
      return "%.2f, %.2f, %.2f mm" % (1000.0*vector.x, 1000.0*vector.y, 1000.0*vector.z)

    stateColor = "ok" if status.state == "finished" else ("busy" if status.robot_busy else "idle")
    self.setStatus(self.trajectoryStateLabel, TRAJECTORY_STATE_NAMES.get(status.state, status.state), stateColor)
    self.setStatus(self.trajectoryMessageLabel, status.message, "error" if status.message_is_error else "idle")
    self.setStatus(self.trajectoryRobotLabel, "Moving" if status.robot_busy else "Not moving", "busy" if status.robot_busy else "idle")
    if status.total_steps > 0:
      self.setStatus(self.trajectoryStepLabel, f"{status.step} of {status.total_steps}, depth {1000.0*status.depth:.1f} mm "
                     f"(steps of {1000.0*status.insertion_step:.1f} mm)", "idle")
    else:
      self.setStatus(self.trajectoryStepLabel, "—", "idle")
    self.setStatus(self.trajectoryPositionLabel, mm(status.robot_position), "idle")
    self.setStatus(self.trajectoryTipLabel, mm(status.tip) + ", angles %.1f°, %.1f°" % (
      math.degrees(status.tip_angle_horizontal), math.degrees(status.tip_angle_vertical)), "idle")
    if status.state == "no_plan":
      self.setStatus(self.trajectoryTipErrorLabel, "—", "idle")  # no target yet
    else:
      self.setStatus(self.trajectoryTipErrorLabel, mm(status.tip_error) + ", angles %.1f°, %.1f°" % (
        math.degrees(status.tip_angle_error_horizontal), math.degrees(status.tip_angle_error_vertical)), "idle")
    if status.step > 0:
      limits = [axis for axis, saturated in [("horizontal", status.saturated_horizontal), ("vertical", status.saturated_vertical)] if saturated]
      correctionText = "horizontal %+.2f mm, vertical %+.2f mm" % (1000.0*status.correction.x, 1000.0*status.correction.z)
      if limits:
        correctionText += " (" + " and ".join(limits) + " at the safety limit)"
      self.setStatus(self.trajectoryCorrectionLabel, correctionText, "busy" if limits else "idle")
    else:
      self.setStatus(self.trajectoryCorrectionLabel, "—", "idle")
    if status.predicted_tips:
      self.setStatus(self.trajectoryPredictionLabel, mm(status.expected_final_tip_error), "idle")
    else:
      self.setStatus(self.trajectoryPredictionLabel, "—", "idle")
    if status.next_valid:
      limits = [axis for axis, saturated in [("horizontal", status.next_saturated_horizontal), ("vertical", status.next_saturated_vertical)] if saturated]
      nextText = "step %d: horizontal %+.2f mm, vertical %+.2f mm" % (
        status.next_step, 1000.0*status.next_correction.x, 1000.0*status.next_correction.z)
      if limits:
        nextText += " (" + " and ".join(limits) + " at the safety limit)"
      self.setStatus(self.nextCorrectionLabel, nextText, "busy" if limits else "idle")
    else:
      self.setStatus(self.nextCorrectionLabel, "—", "idle")

class SmartNeedleROS2Logic(ScriptedLoadableModuleLogic):
  def __init__(self):
    ScriptedLoadableModuleLogic.__init__(self)
    self.rosNode = None
    self.subscriber = None
    self.topic = ""
    self.expectedFrame = ""
    self.lastCount = 0
    self.lastReceipt = None
    self.metadata = {}
    self.points = vtk.vtkPoints()
    self.parentTransform = None  # chosen in the widget; None = on the robot
    self.shapeScale = NEEDLE_SHAPE_UNITS["mm (FBGS-ROS2)"]
    self.onRobot = False
    self.robotProbe = None

    # Robot control (rclpy, created by startControl)
    self.controlContext = None
    self.controlNode = None
    self.controlExecutor = None
    self.moveActionClient = None
    self.commandClient = None
    self.parameterClient = None
    self.robotDescriptionFuture = None
    self.robotDescription = None  # URDF string, also holds the launched zframe_pose
    self.jointLimits = {}
    self.currentJointValues = {joint: 0.0 for joint in CONTROL_JOINTS}
    self.jointStateCount = 0
    self.moveInProgress = False
    self.controlMessages = []

    # Trajectory planning and control (rclpy, on the control node)
    self.trajectoryError = None  # why trajcontrol cannot be used, e.g. its interfaces are not built
    self.planPublishers = {}
    self.trajectoryClients = {}
    self.resetTrajectory()

  # ------------------------------------------ SlicerROS2 ------------------------------------------

  def isSlicerROS2Available(self):
    return slicer.app.moduleManager().module("ROS2") is not None

  def getDefaultROS2Node(self):
    # SlicerROS2's default ROS node, or RuntimeError with a message for the user
    if not self.isSlicerROS2Available():
      raise RuntimeError(SLICERROS2_MISSING_MESSAGE)
    rosNode = slicer.util.getModuleLogic("ROS2").GetDefaultROS2Node()
    if rosNode is None:
      raise RuntimeError("SlicerROS2 is loaded but its default ROS node is not ready. Open the ROS2 module once, then try again.")
    return rosNode

  # ------------------------------------- Robot Initialization -------------------------------------

  def getRobotPackageShareDirectory(self):
    # share/ folder of the robot description package, as SlicerROS2 will look it up
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
      path = os.path.join(prefix, "share", ROBOT_DESCRIPTION_PACKAGE)
      if prefix and os.path.isdir(path):
        return path
    return None

  def robotNode(self):
    try:
      return self.getDefaultROS2Node().GetRobotNodeByName(ROBOT_NAME)
    except RuntimeError:
      return None

  # Check everything that can be checked immediately, then begin looking for the robot.
  # Poll isRobotRunning() until it is True or a timeout, then call stopRobotDiscovery().
  def startRobotDiscovery(self):
    rosNode = self.getDefaultROS2Node()
    if rosNode.GetRobotNodeByName(ROBOT_NAME) is not None:
      raise RuntimeError(f'The robot "{ROBOT_NAME}" is already loaded.')
    if self.getRobotPackageShareDirectory() is None:
      raise RuntimeError(
        f'Slicer cannot find the ROS package "{ROBOT_DESCRIPTION_PACKAGE}", so the robot meshes would not load.\n\n'
        "Start Slicer from a terminal where the workspace that contains the SmartTemplate packages "
        "is sourced (its install/setup.bash).")

    self.stopRobotDiscovery()
    # Temporary parameter client: it becomes ready once ROS discovery finds the node
    self.robotProbe = rosNode.CreateAndAddParameterNode(ROBOT_STATE_PUBLISHER)
    if self.robotProbe is None:
      raise RuntimeError(f"SlicerROS2 could not create a parameter client for {ROBOT_STATE_PUBLISHER}.")

  def isRobotRunning(self):
    return self.robotProbe is not None and self.robotProbe.IsMonitoredNodeReady()

  def stopRobotDiscovery(self):
    if self.robotProbe is None:
      return
    if self.isSlicerROS2Available() and slicer.mrmlScene.IsNodePresent(self.robotProbe):
      self.getDefaultROS2Node().RemoveAndDeleteParameterNodeByNodeID(self.robotProbe.GetID())
    self.robotProbe = None

  def addRobot(self):
    robot = self.getDefaultROS2Node().CreateAndAddRobotNode(ROBOT_NAME, ROBOT_STATE_PUBLISHER, ROBOT_DESCRIPTION_PARAMETER, "", "")
    if robot is None:
      raise RuntimeError("SlicerROS2 could not create the robot node. See the Python console for details.")
    return robot

  def colorRobotModels(self):
    # Colors the robot's link models by name (ROBOT_LINK_COLORS). Returns how many link models it has so far.
    robot = self.robotNode()
    if robot is None:
      return 0
    count = robot.GetNumberOfNodeReferences("model")
    for i in range(count):
      model = robot.GetNthNodeReference("model", i)
      if model is None or model.GetDisplayNode() is None:
        continue
      for keyword, color in ROBOT_LINK_COLORS:
        if keyword in model.GetName():
          model.GetDisplayNode().SetColor(*color)
          break
    return count

  # ----------------------------------------- Registration -----------------------------------------

  def attachRobotToTransform(self, transformNode):
    # Puts the robot's root link (base_link) under transformNode. Its own TF lookup is
    # base_link -> base_link, so the robot is then shown where the registration places it.
    robot = self.robotNode()
    if robot is None or transformNode is None:
      return False
    rootLookup = robot.GetNthNodeReference("lookup", 0)
    if rootLookup is None:
      return False
    if rootLookup.GetTransformNodeID() != transformNode.GetID():
      rootLookup.SetAndObserveTransformNodeID(transformNode.GetID())
    return True

  def getWorldPoseLookup(self):
    # world -> base_link as the robot side broadcasts it, to confirm what was published
    rosNode = self.getDefaultROS2Node()
    lookup = rosNode.GetTf2LookupNodeByParentChild(WORLD_FRAME, ROBOT_BASE_FRAME)
    if lookup is None:
      lookup = rosNode.CreateAndAddTf2LookupNode(WORLD_FRAME, ROBOT_BASE_FRAME)
    return lookup

  def publishRegistration(self, robotToRASMatrix):
    # Publishes base_link -> RAS [mm] as a TransformStamped (SlicerROS2 converts mm to m).
    # Note: world_pose_listener applies only the first message it receives. Its tf2_ros
    # StaticTransformBroadcaster ignores later transforms for a child frame it has already sent,
    # so a new registration needs a robot restart for now.
    rosNode = self.getDefaultROS2Node()
    publisher = rosNode.GetPublisherNodeByTopic(WORLD_POSE_TOPIC)
    if publisher is None:
      publisher = rosNode.CreateAndAddPublisherNode("TransformStamped", WORLD_POSE_TOPIC)
      if publisher is None:
        raise RuntimeError(f"SlicerROS2 could not create a TransformStamped publisher on {WORLD_POSE_TOPIC}.")
    self.getWorldPoseLookup()

    matrix = vtk.vtkMatrix4x4()
    matrix.DeepCopy(robotToRASMatrix)
    message = publisher.GetBlankMessage()
    message.GetHeader().SetFrameId(WORLD_FRAME)
    message.SetChildFrameId(ROBOT_BASE_FRAME)
    message.SetTransform(matrix)
    publisher.Publish(message)

  def isRegistrationPublished(self, robotToRASMatrix):
    # True once TF world -> base_link matches robotToRASMatrix
    lookup = self.getDefaultROS2Node().GetTf2LookupNodeByParentChild(WORLD_FRAME, ROBOT_BASE_FRAME)
    if lookup is None:
      return False
    matrix = vtk.vtkMatrix4x4()
    lookup.GetMatrixTransformToParent(matrix)
    for i in range(3):
      for j in range(4):
        scale = 1.0 if j == 3 else 1000.0  # compare rotation at 1 m
        if abs(matrix.GetElement(i, j) - robotToRASMatrix.GetElement(i, j)) * scale > PUBLISH_TOLERANCE_MM:
          return False
    return True

  # ----------------------------------------- Control Panel -----------------------------------------
  # Uses rclpy, the ROS 2 Python client library, because SlicerROS2 has no action or service
  # clients for smart_template_interfaces. This is the same code path as the SmartTemplate rqt GUI.

  def startControl(self):
    if self.controlNode is not None:
      return

    # rclpy needs PyYAML, which Slicer's Python does not include
    try:
      import yaml
    except ModuleNotFoundError:
      slicer.util.pip_install("pyyaml")
    try:
      import rclpy
      from rclpy.action import ActionClient
      from rclpy.executors import SingleThreadedExecutor
      from rcl_interfaces.srv import GetParameters
      from rcl_interfaces.msg import ParameterType
      from action_msgs.msg import GoalStatus
      from sensor_msgs.msg import JointState
    except ImportError as error:
      raise RuntimeError(
        f"Slicer cannot import rclpy, the ROS 2 Python client library ({error}).\n\n"
        "Start Slicer from a terminal where ROS 2 is sourced, with:\n"
        "    ros2 run slicer_ros2_module slicer")
    try:
      from smart_template_interfaces.action import MoveAndObserve
      from smart_template_interfaces.srv import Command
    except ImportError:
      raise RuntimeError(
        'Slicer cannot import the ROS package "smart_template_interfaces".\n\n'
        "Start Slicer from a terminal where the workspace that contains the SmartTemplate packages "
        "is sourced (its install/setup.bash).")
    self.MoveAndObserve = MoveAndObserve
    self.Command = Command
    self.GetParameters = GetParameters
    self.ParameterType = ParameterType
    self.GoalStatus = GoalStatus

    # A separate rclpy context: SlicerROS2 runs its own ROS node in this process
    self.controlContext = rclpy.context.Context()
    rclpy.init(context=self.controlContext)
    self.controlNode = rclpy.create_node("slicer_smart_template_" + uuid.uuid4().hex[:8], context=self.controlContext)
    self.controlExecutor = SingleThreadedExecutor(context=self.controlContext)
    self.controlExecutor.add_node(self.controlNode)

    self.controlNode.create_subscription(JointState, JOINT_STATES_TOPIC, self.onJointStateMessage, 10)
    self.moveActionClient = ActionClient(self.controlNode, MoveAndObserve, MOVE_ACTION)
    self.commandClient = self.controlNode.create_client(Command, COMMAND_SERVICE)
    self.parameterClient = self.controlNode.create_client(GetParameters, ROBOT_STATE_PUBLISHER + "/get_parameters")
    self.startTrajectory()

  def stopControl(self):
    if self.controlNode is None:
      return
    self.controlExecutor.shutdown(timeout_sec=0)
    self.controlNode.destroy_node()
    self.controlContext.try_shutdown()
    self.controlContext = None
    self.controlNode = None
    self.controlExecutor = None
    self.moveActionClient = None
    self.commandClient = None
    self.parameterClient = None
    self.robotDescriptionFuture = None
    self.robotDescription = None
    self.jointLimits = {}
    self.currentJointValues = {joint: 0.0 for joint in CONTROL_JOINTS}
    self.jointStateCount = 0
    self.moveInProgress = False
    self.trajectoryError = None
    self.planPublishers = {}
    self.trajectoryClients = {}
    self.resetTrajectory()

  # Called from a Qt timer: handles ROS messages and responses, so all callbacks run on the GUI thread
  def spinControl(self):
    if self.controlNode is None:
      return
    for i in range(10):
      self.controlExecutor.spin_once(timeout_sec=0)

    # No result will come if the robot node stopped during a move
    if self.moveInProgress and not self.moveActionClient.server_is_ready():
      self.moveInProgress = False
      self.addControlMessage("error", f"Lost {MOVE_ACTION} during a move. Is smart_template_node still running?")

    # Joint limits come from the robot description, as in the GUI
    if self.robotDescriptionFuture is None and self.parameterClient.service_is_ready():
      request = self.GetParameters.Request()
      request.names = [ROBOT_DESCRIPTION_PARAMETER]
      self.robotDescriptionFuture = self.parameterClient.call_async(request)
      self.robotDescriptionFuture.add_done_callback(self.onRobotDescriptionResponse)

  def getControlStatus(self):
    # Returns (state, text). state: disconnected, waiting, connected or moving
    if self.controlNode is None:
      return "disconnected", "Add the robot to connect"
    waitingFor = []
    if not self.jointLimits:
      waitingFor.append(ROBOT_DESCRIPTION_PARAMETER)
    if not self.moveActionClient.server_is_ready():
      waitingFor.append(MOVE_ACTION)
    if not self.commandClient.service_is_ready():
      waitingFor.append(COMMAND_SERVICE)
    if waitingFor:
      return "waiting", "Waiting for " + ", ".join(waitingFor) + "…"
    if self.moveInProgress:
      return "moving", "Moving…"
    return "connected", "Connected"

  def addControlMessage(self, level, text):
    if self.controlNode is not None:
      stamp = self.controlNode.get_clock().now().to_msg()
      timestamp = f"[{stamp.sec}.{stamp.nanosec:09d}]"
    else:
      timestamp = f"[{time.time():.9f}]"
    self.controlMessages.append((timestamp, level, text))
    {"warning": logging.warning, "error": logging.error}.get(level, logging.info)(f"Control Panel: {text}")

  def takeControlMessages(self):
    messages = self.controlMessages
    self.controlMessages = []
    return messages

  def parseRobotJoints(self, urdfString):
    # Joint limits [mm] of the joints that have a <channel>, as in the GUI
    root = ET.fromstring(urdfString)
    jointLimits = {}
    for jointElement in root.findall("joint"):
      if jointElement.find("channel") is None:
        continue
      limit = jointElement.find("limit")
      if limit is not None:
        jointLimits[jointElement.get("name")] = {"min": 1000*float(limit.get("lower", "nan")),
                                                 "max": 1000*float(limit.get("upper", "nan"))}
    return jointLimits

  def onRobotDescriptionResponse(self, future):
    try:
      response = future.result()
      if not response.values or response.values[0].type != self.ParameterType.PARAMETER_STRING:
        raise ValueError(f"{ROBOT_DESCRIPTION_PARAMETER} parameter is empty or not a string")
      robotDescription = response.values[0].string_value
      jointLimits = self.parseRobotJoints(robotDescription)
    except Exception as error:
      self.addControlMessage("error", f"Failed to read {ROBOT_DESCRIPTION_PARAMETER}: {error}")
      return
    self.robotDescription = robotDescription
    missingJoints = [joint for joint in CONTROL_JOINTS if joint not in jointLimits]
    if missingJoints:
      self.addControlMessage("error", f"{ROBOT_DESCRIPTION_PARAMETER} has no limits for: {', '.join(missingJoints)}")
      return
    self.jointLimits = jointLimits

  def onJointStateMessage(self, message):
    for name, position in zip(message.name, message.position):
      if name in self.currentJointValues:
        self.currentJointValues[name] = position * 1000.0  # m to mm
    self.jointStateCount += 1

  # The move is in progress until the robot sends the action result: goal reached
  # (all joints within MOVE_EPSILON_MM), timed out, or aborted
  def sendMove(self, desiredJointValues):
    if self.moveInProgress:
      self.addControlMessage("warning", "A move is already in progress. Wait for it to finish.")
      return

    # Clamp to the joint limits, with a warning, as in the GUI
    correctedValues = {}
    for joint, value in desiredJointValues.items():
      limits = self.jointLimits.get(joint, {})
      if "min" in limits and value < limits["min"]:
        correctedValues[joint] = limits["min"]
        self.addControlMessage("warning", f"Desired value for {joint} is below the limit. Setting to minimum: {limits['min']} mm")
      elif "max" in limits and value > limits["max"]:
        correctedValues[joint] = limits["max"]
        self.addControlMessage("warning", f"Desired value for {joint} is above the limit. Setting to maximum: {limits['max']} mm")
      else:
        correctedValues[joint] = value

    goal = self.MoveAndObserve.Goal()
    goal.x = float(correctedValues.get("horizontal_joint", 0.0))
    goal.y = float(correctedValues.get("insertion_joint", 0.0))
    goal.z = float(correctedValues.get("vertical_joint", 0.0))
    goal.eps = MOVE_EPSILON_MM
    self.addControlMessage("info", f"Sending goal: x={goal.x:.2f} mm, y={goal.y:.2f} mm, z={goal.z:.2f} mm")
    self.moveInProgress = True
    future = self.moveActionClient.send_goal_async(goal)
    future.add_done_callback(self.onGoalResponse)

  def onGoalResponse(self, future):
    try:
      goalHandle = future.result()
    except Exception as error:
      self.moveInProgress = False
      self.addControlMessage("error", f"Sending goal failed: {error}")
      return
    if not goalHandle.accepted:
      self.moveInProgress = False
      self.addControlMessage("warning", "Goal rejected. If ABORT was sent, press RESUME first.")
      return
    goalHandle.get_result_async().add_done_callback(self.onGoalResult)

  def onGoalResult(self, future):
    self.moveInProgress = False
    try:
      result = future.result().result
      status = future.result().status
    except Exception as error:
      self.addControlMessage("error", f"Getting goal result failed: {error}")
      return
    if status == self.GoalStatus.STATUS_SUCCEEDED:
      self.addControlMessage("info", f"Goal succeeded: joint_err=({result.x:.2f}, {result.y:.2f}, {result.z:.2f}), 3d_error={result.error:.4f}, time={result.time:.2f}s")
    else:
      self.addControlMessage("warning", f"Goal failed with status {status}, error code: {result.error_code}")

  def sendCommand(self, command):
    request = self.Command.Request()
    request.command = command
    future = self.commandClient.call_async(request)
    future.add_done_callback(self.onCommandResponse)

  def onCommandResponse(self, future):
    try:
      self.addControlMessage("info", f"Service request: {future.result().response}")
    except Exception as error:
      self.addControlMessage("error", f"Service call failed: {error!r}")

  # -------------------------------- Trajectory Planning and Control --------------------------------
  # trajcontrol_node (ros2_trajcontrol_cpp) runs the insertion. Slicer sends it the planning points,
  # calls its commands and reads its status, with rclpy on the control node (SlicerROS2 cannot call
  # services or read trajcontrol's own message type).

  def startTrajectory(self):
    # Called by startControl. Without trajcontrol's interfaces the rest of the control still works.
    try:
      from geometry_msgs.msg import PointStamped
      from std_srvs.srv import Trigger
      from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
      from trajcontrol_cpp_interfaces.msg import TrajectoryStatus
    except ImportError as error:
      self.trajectoryError = (f'Slicer cannot import the ROS package "trajcontrol_cpp_interfaces" ({error}). '
                              "Build ros2_trajcontrol_cpp in the workspace that Slicer is started from.")
      return
    self.PointStamped = PointStamped
    self.Trigger = Trigger
    self.planPublishers = {SKIN_ENTRY_NODE_NAME: self.controlNode.create_publisher(PointStamped, PLANNING_SKIN_ENTRY_TOPIC, 10),
                           TARGET_NODE_NAME: self.controlNode.create_publisher(PointStamped, PLANNING_TARGET_TOPIC, 10)}
    self.trajectoryClients = {command: self.controlNode.create_client(Trigger, f"{TRAJCONTROL_NODE}/{command}")
                              for command in TRAJCONTROL_COMMANDS}
    # trajcontrol keeps its latest status for subscribers that start later
    statusQoS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    self.controlNode.create_subscription(TrajectoryStatus, TRAJCONTROL_STATUS_TOPIC, self.onTrajectoryStatus, statusQoS)

  def resetTrajectory(self):
    self.trajectoryStatus = None       # latest trajcontrol_cpp_interfaces/TrajectoryStatus
    self.trajectoryStatusCount = 0
    self.trajectoryHistory = []        # one record per insertion step, see onTrajectoryStatus
    self.trajectoryCallPending = None  # command waiting for its response
    self.trajectoryFailureCount = 0    # commands that failed or were refused
    self.lastTrajectoryResponse = ""
    self.ghostPending = None           # shape before the next step, see updateShapeGhost
    self.ghostStep = None              # step that the shape ghost was taken before

  def getTrajectoryConnection(self):
    # Returns (state, text). state: disconnected, error, waiting or connected
    if self.controlNode is None:
      return "disconnected", "Add the robot to connect"
    if self.trajectoryError:
      return "error", self.trajectoryError
    missing = [f"{TRAJCONTROL_NODE}/{command}" for command, client in self.trajectoryClients.items() if not client.service_is_ready()]
    if missing or self.trajectoryStatus is None:
      return "waiting", ("Waiting for trajcontrol. Start it with:\n"
                         "    ros2 launch trajcontrol_cpp trajcontrol.launch.py")
    return "connected", "Connected"

  def getPlanPointNode(self, name, create=False):
    # The markup point list for the skin entry or target, which holds one point
    node = slicer.mrmlScene.GetFirstNodeByName(name)
    if node is not None and node.IsA("vtkMRMLMarkupsFiducialNode"):
      return node
    if not create:
      return None
    node = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLMarkupsFiducialNode", name)
    node.CreateDefaultDisplayNodes()
    node.SetMaximumNumberOfControlPoints(1)
    node.SetMarkupLabelFormat({SKIN_ENTRY_NODE_NAME: "Skin Entry", TARGET_NODE_NAME: "Target"}[name])
    node.GetDisplayNode().SetSelectedColor(*PLAN_POINT_COLORS[name])
    node.GetDisplayNode().SetColor(*PLAN_POINT_COLORS[name])
    return node

  def getPlanPoint(self, name):
    # RAS position [mm] of the skin entry or target, or None if it is not placed
    node = self.getPlanPointNode(name)
    if node is None or node.GetNumberOfDefinedControlPoints() < 1:
      return None
    for i in range(node.GetNumberOfControlPoints()):
      if node.GetNthControlPointPositionStatus(i) == node.PositionDefined:
        position = [0.0, 0.0, 0.0]
        node.GetNthControlPointPositionWorld(i, position)
        return position
    return None

  def sendPlan(self, skinEntryRAS, targetRAS):
    # Publishes both points in the world frame (RAS) in meters. trajcontrol transforms them to the
    # robot frame with the registration (TF world -> base_link).
    if not self.planPublishers:
      raise RuntimeError(self.trajectoryError or "Add the robot to connect")
    for name, position in [(SKIN_ENTRY_NODE_NAME, skinEntryRAS), (TARGET_NODE_NAME, targetRAS)]:
      publisher = self.planPublishers[name]
      if publisher.get_subscription_count() == 0:
        raise RuntimeError(f"Nothing receives {publisher.topic_name}. Is trajcontrol running?")
      message = self.PointStamped()
      message.header.frame_id = WORLD_FRAME
      message.header.stamp = self.controlNode.get_clock().now().to_msg()
      message.point.x, message.point.y, message.point.z = [value / 1000.0 for value in position]  # mm to m
      publisher.publish(message)

  def callTrajectory(self, command):
    # Calls a trajcontrol command (TRAJCONTROL_COMMANDS). Refusals also appear in its status message.
    client = self.trajectoryClients.get(command)
    if client is None or not client.service_is_ready():
      self.onTrajectoryFailure(f"{TRAJCONTROL_COMMANDS[command]}: trajcontrol is not available")
      return
    if self.trajectoryCallPending is not None:
      logging.warning(f"Trajectory: {TRAJCONTROL_COMMANDS[command]} ignored, waiting for {TRAJCONTROL_COMMANDS[self.trajectoryCallPending]}")
      return
    self.trajectoryCallPending = command
    future = client.call_async(self.Trigger.Request())
    future.add_done_callback(lambda future: self.onTrajectoryResponse(command, future))

  def onTrajectoryResponse(self, command, future):
    self.trajectoryCallPending = None
    try:
      response = future.result()
    except Exception as error:
      self.onTrajectoryFailure(f"{TRAJCONTROL_COMMANDS[command]} failed: {error!r}")
      return
    if response.success:
      self.lastTrajectoryResponse = response.message
      logging.info(f"Trajectory: {response.message}")
    else:
      self.onTrajectoryFailure(response.message)

  def onTrajectoryFailure(self, message):
    self.lastTrajectoryResponse = message
    self.trajectoryFailureCount += 1
    logging.warning(f"Trajectory: {message}")

  def onTrajectoryStatus(self, status):
    self.trajectoryStatus = status
    self.trajectoryStatusCount += 1
    # One record per step, for displays of the insertion. A step's record is updated until the next
    # step starts (e.g. the final tip). Robot frame (x horizontal, y insertion, z vertical) in mm.
    if status.state == "no_plan" or (self.trajectoryHistory and status.step < self.trajectoryHistory[-1]["step"]):
      self.trajectoryHistory = []
    if status.step > 0:
      record = self.getStepRecord(status)
      if self.trajectoryHistory and self.trajectoryHistory[-1]["step"] == status.step:
        self.trajectoryHistory[-1] = record
      else:
        self.trajectoryHistory.append(record)

  def getStepRecord(self, status):
    def mm(vector):
      return [1000.0*vector.x, 1000.0*vector.y, 1000.0*vector.z]
    return {"step": status.step,
            "state": status.state,
            "robot_mm": mm(status.robot_position),         # needle guide before the step
            "tip_mm": mm(status.tip),                       # needle tip the step was computed from
            "tip_error_mm": mm(status.tip_error),           # tip - target
            "command_mm": mm(status.command),               # needle guide position sent for the step
            "correction_mm": [1000.0*status.correction.x, 1000.0*status.correction.z],  # horizontal, vertical
            "saturated": [status.saturated_horizontal, status.saturated_vertical]}

  def getLatestCorrection(self):
    # Lateral correction [mm] (horizontal, vertical) of the latest step, or None before the first step
    return self.trajectoryHistory[-1]["correction_mm"] if self.trajectoryHistory else None

  def getNextCorrection(self):
    # Lateral correction [mm] (horizontal, vertical) that the next Step would make, from trajcontrol's
    # preview, or None when Step is not possible
    status = self.trajectoryStatus
    if status is None or not status.next_valid:
      return None
    return [1000.0*status.next_correction.x, 1000.0*status.next_correction.z]

  def updateCorrectionArrow(self, status, scale):
    # Arrow for the next step's correction (status None: hide it). It starts on the needle at the
    # skin entry depth and points along the needle guide's sideways move, scale mm per mm of
    # correction. It is drawn in the robot frame under the robot's base_link, so the registration
    # places it.
    robot = self.robotNode()
    base = robot.GetNthNodeReference("lookup", 0) if robot is not None else None
    arrow = None
    if status is not None and status.next_valid and not status.robot_busy and base is not None:
      arrow = self.getCorrectionArrow([status.robot_position.x, status.skin_entry.y, status.robot_position.z],
                                      status.next_correction, scale,
                                      status.next_saturated_horizontal or status.next_saturated_vertical)
    self.showArrow(CORRECTION_ARROW_NAME, arrow, 1.0, base)

  def getCorrectionArrow(self, startM, correctionM, scale, saturated):
    # Arrow description for showArrow: start [m] and correction (x, z) [m] in the robot frame, or
    # None when the correction is too small to show
    correction = [1000.0*correctionM.x, 0.0, 1000.0*correctionM.z]
    if math.sqrt(correction[0]**2 + correction[2]**2) < CORRECTION_ARROW_MIN_MM:
      return None
    start = [1000.0*v for v in startM]
    return (tuple(round(v, 3) for v in start + correction), round(scale, 2), saturated)

  def showArrow(self, name, arrow, opacity, base):
    # Shows arrow (from getCorrectionArrow) as the model name under base, or hides it (arrow None)
    if not hasattr(self, "arrowsShown"):
      self.arrowsShown = {}  # name -> arrow description of the model's polydata
    model = slicer.mrmlScene.GetFirstNodeByName(name)
    if arrow is None:
      if model is not None and model.GetDisplayVisibility():
        model.SetDisplayVisibility(False)
      return
    if model is None:
      model = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLModelNode", name)
      model.CreateDefaultDisplayNodes()
      model.GetDisplayNode().SetVisibility2D(True)
      model.GetDisplayNode().SetOpacity(opacity)
      self.arrowsShown[name] = None
    if model.GetTransformNodeID() != base.GetID():
      model.SetAndObserveTransformNodeID(base.GetID())
    if arrow != self.arrowsShown.get(name):
      self.arrowsShown[name] = arrow
      model.SetAndObservePolyData(self.makeArrow(arrow[0][:3], arrow[0][3:], arrow[1]))
      model.GetDisplayNode().SetColor(*(CORRECTION_ARROW_SATURATED_COLOR if arrow[2] else CORRECTION_ARROW_COLOR))
    if not model.GetDisplayVisibility():
      model.SetDisplayVisibility(True)

  def makeArrow(self, start, vector, scale):
    # Arrow from start along vector, scale times its length, with a fixed thickness [mm]
    length = scale * math.sqrt(sum(v*v for v in vector))
    direction = [v / math.sqrt(sum(w*w for w in vector)) for v in vector]
    source = vtk.vtkArrowSource()
    source.SetTipLength(min(0.5, 4.0 / length))   # a 4 mm tip, at most half the arrow
    source.SetTipRadius(1.0 / 15.0)               # with the 15 mm cross-section scale below: 1 mm
    source.SetShaftRadius(0.5 / 15.0)             # 0.5 mm
    source.SetTipResolution(24)
    source.SetShaftResolution(24)
    # vtkArrowSource points along x from the origin, 1 long: scale it, then turn x to direction
    side = [0.0, 1.0, 0.0] if abs(direction[1]) < 0.9 else [1.0, 0.0, 0.0]
    normal = [direction[1]*side[2] - direction[2]*side[1], direction[2]*side[0] - direction[0]*side[2],
              direction[0]*side[1] - direction[1]*side[0]]
    norm = math.sqrt(sum(v*v for v in normal))
    normal = [v / norm for v in normal]
    binormal = [direction[1]*normal[2] - direction[2]*normal[1], direction[2]*normal[0] - direction[0]*normal[2],
                direction[0]*normal[1] - direction[1]*normal[0]]
    matrix = vtk.vtkMatrix4x4()
    for row in range(3):
      matrix.SetElement(row, 0, direction[row] * length)
      matrix.SetElement(row, 1, normal[row] * 15.0)
      matrix.SetElement(row, 2, binormal[row] * 15.0)
      matrix.SetElement(row, 3, start[row])
    transform = vtk.vtkTransform()
    transform.SetMatrix(matrix)
    transformFilter = vtk.vtkTransformPolyDataFilter()
    transformFilter.SetInputConnection(source.GetOutputPort())
    transformFilter.SetTransform(transform)
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputConnection(transformFilter.GetOutputPort())
    normals.Update()
    arrow = vtk.vtkPolyData()
    arrow.DeepCopy(normals.GetOutput())
    return arrow

  def updateShapeGhost(self, status, show, scale):
    # Ghost of the sensed shape before the latest step. While a step is possible and the robot is
    # still, the shape is noted (its polydata and pose in base_link); when the step starts, the noted
    # shape becomes the ghost. It is drawn under base_link, so the registration places it.
    robot = self.robotNode()
    base = robot.GetNthNodeReference("lookup", 0) if robot is not None else None
    state = status.state if status is not None else ""
    if status is not None and state not in STEP_STATES + ["stepping", "finished"]:
      self.ghostPending = None
      self.setShapeGhost(None, base)  # a new insertion (or reset)
    ghost = slicer.mrmlScene.GetFirstNodeByName(PREVIOUS_SHAPE_GHOST_NAME)
    if base is None or status is None:
      if ghost is not None:
        ghost.SetDisplayVisibility(False)
      self.showArrow(LAST_CORRECTION_ARROW_NAME, None, LAST_CORRECTION_ARROW_OPACITY, base)
      return

    pending = self.ghostPending
    if pending is not None and (state == "stepping" or status.step != pending["step"]):
      self.ghostPending = None
      ghost = self.setShapeGhost(pending["shape"], base)
      self.ghostStep = status.step
    if state in STEP_STATES and not status.robot_busy:
      self.ghostPending = {"step": status.step, "shape": self.getFreshShapeInFrame(base)}
    if ghost is not None and ghost.GetDisplayVisibility() != show:
      ghost.SetDisplayVisibility(show)

    # The ghost's step correction, from where the needle guide was (command - correction) at the
    # skin entry depth, like the next correction's arrow
    arrow = None
    if show and ghost is not None and status.step == self.ghostStep:
      start = [status.command.x - status.correction.x, status.skin_entry.y, status.command.z - status.correction.z]
      arrow = self.getCorrectionArrow(start, status.correction, scale,
                                      status.saturated_horizontal or status.saturated_vertical)
    self.showArrow(LAST_CORRECTION_ARROW_NAME, arrow, LAST_CORRECTION_ARROW_OPACITY, base)

  def getFreshShapeInFrame(self, frame):
    # (polydata, shape -> frame matrix) of the current sensed shape on the robot, or None. The
    # polydata is kept as it is: each new shape replaces the model's polydata.
    if self.lastReceipt is None or time.monotonic() - self.lastReceipt > NEEDLE_STALE_TIMEOUT_S:
      return None
    model = slicer.mrmlScene.GetFirstNodeByName(NEEDLE_MODEL_NAME)
    if model is None or model.GetPolyData() is None or model.GetParentTransformNode() is None:
      return None
    matrix = vtk.vtkMatrix4x4()
    slicer.vtkMRMLTransformNode.GetMatrixTransformBetweenNodes(model.GetParentTransformNode(), frame, matrix)
    return model.GetPolyData(), matrix

  def setShapeGhost(self, entry, base):
    # Shows entry (from getFreshShapeInFrame) as a faint model under base, or removes the ghost
    # (entry None). Returns the ghost model.
    model = slicer.mrmlScene.GetFirstNodeByName(PREVIOUS_SHAPE_GHOST_NAME)
    if entry is None:
      if model is not None:
        slicer.mrmlScene.RemoveNode(model)
      return None
    if model is None:
      model = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLModelNode", PREVIOUS_SHAPE_GHOST_NAME)
      model.CreateDefaultDisplayNodes()
      model.GetDisplayNode().SetColor(*PREVIOUS_SHAPE_GHOST_COLOR)
      model.GetDisplayNode().SetOpacity(PREVIOUS_SHAPE_GHOST_OPACITY)
      model.GetDisplayNode().SetVisibility2D(True)
    transform = vtk.vtkTransform()
    transform.SetMatrix(entry[1])
    transformFilter = vtk.vtkTransformPolyDataFilter()
    transformFilter.SetInputData(entry[0])
    transformFilter.SetTransform(transform)
    transformFilter.Update()
    poly = vtk.vtkPolyData()
    poly.DeepCopy(transformFilter.GetOutput())
    model.SetAndObservePolyData(poly)
    if model.GetTransformNodeID() != base.GetID():
      model.SetAndObserveTransformNodeID(base.GetID())
    return model

  # -------------------------------------- Sensorized Needle --------------------------------------

  def getNeedleModel(self):
    # Reuse the model already in the scene (e.g. after a module reload) instead of adding a copy.
    # A new one is created when there is none, e.g. after the scene was closed.
    model = slicer.mrmlScene.GetFirstNodeByName(NEEDLE_MODEL_NAME)
    if model is not None and model.IsA("vtkMRMLModelNode"):
      return model

    model = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLModelNode", NEEDLE_MODEL_NAME)
    model.CreateDefaultDisplayNodes()
    model.GetDisplayNode().SetColor(0.678, 0.847, 0.902)
    model.GetDisplayNode().SetVisibility2D(True)
    model.SetDisplayVisibility(False)
    return model

  def getNeedleFrameTransform(self, frame):
    # The robot's TF lookup for the link named frame (e.g. needle), or None
    robot = self.robotNode()
    if robot is None:
      return None
    for i in range(robot.GetNumberOfNodeReferences("lookup")):
      lookup = robot.GetNthNodeReference("lookup", i)
      if lookup is not None and lookup.GetChildID() == frame:
        return lookup
    return None

  def updateNeedleParent(self, frame):
    # The chosen transform, else the robot's link for the shape frame, else none (shape frame at the RAS origin)
    model = self.getNeedleModel()
    if self.parentTransform is not None and slicer.mrmlScene.IsNodePresent(self.parentTransform):
      parent = self.parentTransform
    else:
      parent = self.getNeedleFrameTransform(frame)
    self.onRobot = parent is not None and parent is not self.parentTransform
    parentID = parent.GetID() if parent is not None else None
    if model.GetTransformNodeID() != parentID:
      model.SetAndObserveTransformNodeID(parentID)

  def start(self, topic, frame, shapeScale=1.0):
    self.stop()
    if not self.isSlicerROS2Available():
      raise RuntimeError(SLICERROS2_MISSING_MESSAGE)
    if not topic.strip() or not frame.strip():
      raise ValueError("Topic and expected frame are required")

    self.expectedFrame = frame.strip()
    self.topic = topic.strip()
    self.shapeScale = shapeScale
    # Subscribe through SlicerROS2's default ROS node. Creating and removing a ROS node of
    # our own crashes Slicer (SlicerROS2 segfaults when a removed vtkMRMLROS2NodeNode is deleted).
    self.rosNode = self.getDefaultROS2Node()
    self.subscriber = self.rosNode.CreateAndAddSubscriberNode("PoseArray", self.topic)
    if self.subscriber is None:
      self.rosNode = None
      raise RuntimeError(f"SlicerROS2 could not subscribe to {self.topic} (PoseArray)")

    self.lastCount = 0
    self.lastReceipt = None
    self.metadata = {}
    self.getNeedleModel().SetDisplayVisibility(False)

  def stop(self):
    if self.subscriber is not None and slicer.mrmlScene.IsNodePresent(self.subscriber):
      self.rosNode.RemoveAndDeleteSubscriberNode(self.topic)
    self.rosNode = None
    self.subscriber = None
    self.lastReceipt = None
    model = slicer.mrmlScene.GetFirstNodeByName(NEEDLE_MODEL_NAME)
    if model is not None:
      model.SetDisplayVisibility(False)

  # Returns (state, status text), state as in STATUS_COLORS
  def poll(self):
    if self.subscriber is None:
      return "idle", "Stopped"

    count = self.subscriber.GetNumberOfMessages()
    if count != self.lastCount:
      self.lastCount = count
      try:
        self.consume(self.subscriber.GetLastMessage())
        self.lastReceipt = time.monotonic()
      except Exception:
        self.lastReceipt = None
        self.getNeedleModel().SetDisplayVisibility(False)
        raise

    if self.lastReceipt is None:
      return "busy", "Waiting for shape…"
    age = time.monotonic() - self.lastReceipt
    if age > NEEDLE_STALE_TIMEOUT_S:
      self.getNeedleModel().SetDisplayVisibility(False)
      return "busy", f"Stale: no new shape for {age:.1f} s (hidden)"
    if self.parentTransform is not None:
      placement = f"under {self.parentTransform.GetName()}"
    elif self.onRobot:
      placement = "on the robot"
    else:
      # Shown, but at the RAS origin
      return "busy", (f'Receiving — {self.metadata["points"]} points, not on the robot: add the robot, '
                      f'launched with needle_type:=smartneedle so that it has the "{self.metadata["frame"]}" frame')
    return "ok", f'Receiving — {self.metadata["points"]} points; frame: {self.metadata["frame"]}, {placement}'

  def consume(self, message):
    header = message.GetHeader()
    frame = header.GetFrameId()
    if frame != self.expectedFrame:
      raise ValueError(f"Expected frame {self.expectedFrame!r}, received {frame!r}")
    poses = message.GetPoses()
    if len(poses) < 2:
      raise ValueError("Shape needs at least two poses")

    points = vtk.vtkPoints()
    for matrix in poses:
      # SlicerROS2 has already converted ROS meters to Slicer millimeters (multiplied by 1000)
      xyz = [matrix.GetElement(i, 3) * self.shapeScale for i in range(3)]
      if not all(math.isfinite(v) for v in xyz):
        raise ValueError("Shape contains non-finite coordinates")
      points.InsertNextPoint(*xyz)

    # Polyline through the points, then a tube around it
    line = vtk.vtkPolyLine()
    line.GetPointIds().SetNumberOfIds(points.GetNumberOfPoints())
    for i in range(points.GetNumberOfPoints()):
      line.GetPointIds().SetId(i, i)
    cells = vtk.vtkCellArray()
    cells.InsertNextCell(line)
    poly = vtk.vtkPolyData()
    poly.SetPoints(points)
    poly.SetLines(cells)

    tube = vtk.vtkTubeFilter()
    tube.SetInputData(poly)
    tube.SetRadius(0.5)
    tube.SetNumberOfSides(12)
    tube.CappingOn()
    tube.Update()
    geometry = vtk.vtkPolyData()
    geometry.DeepCopy(tube.GetOutput())

    model = self.getNeedleModel()
    model.SetAndObservePolyData(geometry)
    self.updateNeedleParent(frame)
    model.SetDisplayVisibility(True)
    self.points = points

    # Tip: the last point (the first is the needle hub)
    tip = list(points.GetPoint(points.GetNumberOfPoints()-1))
    tipRAS = None
    if model.GetParentTransformNode() is not None:
      toRAS = vtk.vtkGeneralTransform()
      model.GetParentTransformNode().GetTransformToWorld(toRAS)
      tipRAS = list(toRAS.TransformPoint(tip))
    stamp = header.GetStamp()
    self.metadata = {"frame": frame, "points": len(poses),
                     "stamp": f"{stamp.GetSec()}.{stamp.GetNanosec():09d}",
                     "tip_local_mm": tip, "tip_ras_mm": tipRAS}
    model.SetAttribute("SmartNeedleROS2.Header", json.dumps(self.metadata))

  def setParentTransform(self, node):
    self.parentTransform = node
    self.updateNeedleParent(self.expectedFrame)

  def snapshot(self):
    if self.lastReceipt is None or time.monotonic() - self.lastReceipt > NEEDLE_STALE_TIMEOUT_S:
      raise ValueError("Receive a fresh valid shape before saving a snapshot")

    model = self.getNeedleModel()
    node = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLModelNode", "ROS2NeedleSnapshot")
    node.CreateDefaultDisplayNodes()
    poly = vtk.vtkPolyData()
    poly.DeepCopy(model.GetPolyData())
    node.SetAndObservePolyData(poly)
    node.GetDisplayNode().SetColor(1.0, 0.8, 0.2)
    node.SetAttribute("SmartNeedleROS2.Header", json.dumps(self.metadata))
    node.SetAndObserveTransformNodeID(model.GetTransformNodeID())
    if node.GetParentTransformNode():
      slicer.vtkSlicerTransformLogic().hardenTransform(node)
    return node

class SmartNeedleROS2Test(ScriptedLoadableModuleTest):
  # No mrmlScene.Clear() here: SlicerROS2 crashes Slicer when the scene is closed with a robot
  # loaded. The test removes the nodes it adds instead.
  def runTest(self):
    self.test_shape()

  def test_shape(self):
    logic = SmartNeedleROS2Logic()
    logic.expectedFrame = "needle_base"  # not a robot frame: shown without a parent transform
    logic.shapeScale = NEEDLE_SHAPE_UNITS["m (ROS standard)"]

    # Stand-in for the generated SlicerROS2 wrapper, which exposes already-converted mm matrices
    import types
    stamp = types.SimpleNamespace(GetSec=lambda: 42, GetNanosec=lambda: 123)
    header = types.SimpleNamespace(GetFrameId=lambda: "needle_base", GetStamp=lambda: stamp)
    base, tip = vtk.vtkMatrix4x4(), vtk.vtkMatrix4x4()
    tip.SetElement(2, 3, 100.0)
    message = types.SimpleNamespace(GetHeader=lambda: header, GetPoses=lambda: (base, tip))

    logic.consume(message)
    self.assertEqual(logic.metadata["tip_local_mm"], [0., 0., 100.])
    self.assertGreater(logic.getNeedleModel().GetPolyData().GetNumberOfPoints(), 0)

    logic.lastReceipt = time.monotonic()
    snapshot = logic.snapshot()
    tip.SetElement(2, 3, 200.)
    logic.consume(message)
    self.assertAlmostEqual(snapshot.GetPolyData().GetBounds()[5], 100.)

    # FBGS-ROS2 millimeters: SlicerROS2 multiplied them by 1000
    logic.shapeScale = NEEDLE_SHAPE_UNITS["mm (FBGS-ROS2)"]
    tip.SetElement(2, 3, 196391.6)
    logic.consume(message)
    self.assertAlmostEqual(logic.metadata["tip_local_mm"][2], 196.3916, places=3)  # vtkPoints are float32

    logic.expectedFrame = "wrong_frame"
    with self.assertRaises(ValueError):
      logic.consume(message)

    logic.stop()
    slicer.mrmlScene.RemoveNode(snapshot)
    slicer.mrmlScene.RemoveNode(logic.getNeedleModel())
