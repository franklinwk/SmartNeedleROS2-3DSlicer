#=========================================================================

#  Program:   Smart Needle ROS2 - Z-Frame Registration
#  Language:  Python

#  Z-frame registration from BRP_ProstateTemplateBiopsy (ProstateTemplateBiopsy.py): the same
#  masking, retries with different thresholds, result check, and repair of a missing fiducial.
#  The parameters that the BRP module reads from its widgets are attributes of this logic.

#=========================================================================
import os
import vtk, slicer
import vtk.util.numpy_support
import re
import math
import numpy as np

# Z-frame configurations offered in the Registration section. Paths are relative to Resources/ZFrameConfigs.
ZFRAME_CONFIGS = [
  {"name": "Z-Frame 001 - Seven Fiducials", "zframeConfig": "z001",
   "configFile": "zframe001/zframe001.txt", "zframeModel": "zframe001/zframe001-model.vtk"},
]

# Automatic registration defaults (BRP Resources/Defaults.ini)
DEFAULT_THRESHOLD_PERCENTAGE = 0.08
DEFAULT_FIDUCIAL_SIZE_MINIMUM = 300
DEFAULT_FIDUCIAL_SIZE_MAXIMUM = 2000
DEFAULT_BORDER_MARGIN = 5
DEFAULT_REMOVE_ORIENTATION = False
DEFAULT_REMOVE_BORDER_ISLANDS = True
DEFAULT_REPAIR_FIDUCIALS = True
DEFAULT_RETRY_FAILED = True
THRESHOLD_MINIMUM = 0.0  # threshold slider range
THRESHOLD_MAXIMUM = 1.0

ZFRAME_TRANSFORM_NAME = "ZFrameTransform"
ZFRAME_POSE_TRANSFORM_NAME = "zframe_pose"
ZFRAME_MODEL_NAME = "ZFrameModel"
MASKED_VOLUME_NAME = "MaskedCalibrationVolume"
MASKED_LABELMAP_NAME = "MaskedCalibrationLabelMapVolume"
TEMP_LABELMAP_NAME = "TempLabelMapVolume"

ZFRAME_MODULE_MISSING_MESSAGE = (
  "The ZFrameRegistrationScripted module is not loaded in this Slicer.\n\n"
  "Get it from https://github.com/SNRLab/ZFrameRegistration-ProstateTemplateBiopsy and add its "
  "ZFrameRegistrationScripted folder to Edit > Application Settings > Modules > Additional module paths.")

class ZFrameRegistrationLogic:
  def __init__(self, zframeConfigsPath):
    self.zframeConfigsPath = zframeConfigsPath

    # Automatic registration parameters
    self.defaultThresholdPercentage = DEFAULT_THRESHOLD_PERCENTAGE
    self.thresholdPercentage = DEFAULT_THRESHOLD_PERCENTAGE  # changed by the retries
    self.fiducialSizeMinimum = DEFAULT_FIDUCIAL_SIZE_MINIMUM
    self.fiducialSizeMaximum = DEFAULT_FIDUCIAL_SIZE_MAXIMUM
    self.borderMargin = DEFAULT_BORDER_MARGIN
    self.removeOrientation = DEFAULT_REMOVE_ORIENTATION
    self.removeBorderIslands = DEFAULT_REMOVE_BORDER_ISLANDS
    self.repairFiducials = DEFAULT_REPAIR_FIDUCIALS
    self.retryFailed = DEFAULT_RETRY_FAILED

    # Loaded Z-frame configuration
    self.zframeConfig = ""
    self.frameTopology = []
    self.frameTopologyString = ""
    self.zFrameFiducials = []
    self.zFrameFlipMatrix = None  # 180 degree rotation that maps the Z-frame onto itself, if any
    self.zFrameFlipAxis = None
    self.zFrameModelNode = None

    self.increaseThresholdForRetry = False
    self.increaseThresholdForRepair = False

  def removeNodeByName(self, nodeName):
    nodes = slicer.util.getNodes(nodeName)
    for node in nodes.values():
      slicer.mrmlScene.RemoveNode(node)

  def getZFrameTransformNode(self):
    # Reuse the transform already in the scene (e.g. after a module reload)
    transformNode = slicer.mrmlScene.GetFirstNodeByName(ZFRAME_TRANSFORM_NAME)
    if transformNode is None or not transformNode.IsA("vtkMRMLLinearTransformNode"):
      transformNode = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLLinearTransformNode", ZFRAME_TRANSFORM_NAME)
    return transformNode

  def getZFramePoseTransformNode(self):
    # The robot's base_link as a child of the Z-frame: its matrix is zframe_pose, which maps Z-frame
    # coordinates to base_link coordinates, so it is set as the transform from parent.
    transformNode = slicer.mrmlScene.GetFirstNodeByName(ZFRAME_POSE_TRANSFORM_NAME)
    if transformNode is None or not transformNode.IsA("vtkMRMLLinearTransformNode"):
      transformNode = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLLinearTransformNode", ZFRAME_POSE_TRANSFORM_NAME)
    zFrameTransformNode = self.getZFrameTransformNode()
    if transformNode.GetParentTransformNode() != zFrameTransformNode:
      transformNode.SetAndObserveTransformNodeID(zFrameTransformNode.GetID())
    return transformNode

  def numpy_to_vtk_image_data(self, numpy_array):
    image_data = vtk.vtkImageData()
    flat_data_array = numpy_array.transpose(2,1,0).flatten()
    vtk_data = vtk.util.numpy_support.numpy_to_vtk(num_array=flat_data_array, deep=True, array_type=vtk.VTK_FLOAT)
    shape = numpy_array.shape

    image_data.GetPointData().SetScalars(vtk_data)
    image_data.SetDimensions(shape[0], shape[1], shape[2])
    return image_data

  # ----------------------------------------- Registration -----------------------------------------

  # Returns (result, outputTransform)
  def register(self, inputVolume, zframeConfigIndex):
    if slicer.app.moduleManager().module("ZFrameRegistrationScripted") is None:
      raise RuntimeError(ZFRAME_MODULE_MISSING_MESSAGE)

    self.loadZFrameConfig(zframeConfigIndex)

    self.increaseThresholdForRetry = False
    result, outputTransform = self.registerZFrame(inputVolume)
    self.increaseThresholdForRetry = False

    if self.zFrameModelNode and self.zFrameModelNode.GetDisplayNode():
      self.zFrameModelNode.SetAndObserveTransformNodeID(outputTransform.GetID())
      self.zFrameModelNode.GetDisplayNode().SetVisibility2D(True)
      self.zFrameModelNode.SetDisplayVisibility(True)

    return result, outputTransform

  def runZFrameRegistration(self, zFrameMaskedVolume, outputTransform):
    import ZFrameRegistrationScripted

    # Crop if not 256x256
    # TODO: Pad images smaller than 256 by 256
    zFrameMaskedVolumeDims = zFrameMaskedVolume.GetImageData().GetDimensions()
    if zFrameMaskedVolumeDims[0] != 256 and zFrameMaskedVolumeDims[1] != 256:
      self.cropVolume(zFrameMaskedVolume, 256, 256)

    centerOfMassSlice = int(self.findCentroidOfVolume(zFrameMaskedVolume)[2])

    # Run zFrameRegistration Scripted module
    registrationLogic = ZFrameRegistrationScripted.ZFrameRegistrationScriptedLogic()
    registrationLogic.run(zFrameMaskedVolume, outputTransform, self.zframeConfig, f'{len(self.zFrameFiducials)}-fiducial', self.frameTopologyString, centerOfMassSlice-3, centerOfMassSlice+3)

    if self.removeOrientation:
      self.removeOrientationComponent(outputTransform)

  def registerZFrame(self, inputVolume):
    # Perform the calibration step to calculate the Z-frame to RAS matrix
    outputTransform = self.getZFrameTransformNode()

    if not inputVolume:
      return False, outputTransform

    # First try without repair methods
    loopRegistration = True
    while loopRegistration:
      zFrameMaskedVolume = self.createMaskedVolumeBySize(inputVolume, False)
      if zFrameMaskedVolume.GetImageData().GetScalarRange()[1] > 0:
        self.runZFrameRegistration(zFrameMaskedVolume, outputTransform)
      else:
        print("Masked volume empty")
      regResult = self.checkRegistrationResult(outputTransform, zFrameMaskedVolume, self.zFrameFiducials)
      if not regResult:
        # Try to process at different thresholds
        if self.retryFailed:
          if not self.increaseThresholdForRetry:
            if not (self.thresholdPercentage <= THRESHOLD_MINIMUM):
              self.thresholdPercentage = self.thresholdPercentage - 0.02
              print(f'Retrying; decreasing threshold percentage to {self.thresholdPercentage}')
              loopRegistration = True
            else:
              self.increaseThresholdForRetry = True
              self.thresholdPercentage = self.defaultThresholdPercentage + 0.04
              print(f'Retrying; increasing threshold percentage to {self.thresholdPercentage}')
              loopRegistration = True
          else:
            if not (self.thresholdPercentage >= (THRESHOLD_MAXIMUM/5)):
              self.thresholdPercentage = self.thresholdPercentage + 0.04
              print(f'Retrying; increasing threshold percentage to {self.thresholdPercentage}')
              loopRegistration = True
            else:
              print("Retries failed; Moving on to repair attempt")
              self.thresholdPercentage = self.defaultThresholdPercentage
              loopRegistration = False
        else:
          loopRegistration = False
      else:
        loopRegistration = False
        return True, outputTransform

    if self.repairFiducials:
      zFrameMaskedVolume = self.createMaskedVolumeBySize(inputVolume, True)
      if zFrameMaskedVolume.GetImageData().GetScalarRange()[1] > 0:
        self.runZFrameRegistration(zFrameMaskedVolume, outputTransform)
      else:
        print("Masked volume empty")

      regResult = self.checkRegistrationResult(outputTransform, zFrameMaskedVolume, self.zFrameFiducials)
      return regResult, outputTransform

    return False, outputTransform

  def removeOrientationComponent(self, transformNode):
    # Get the transformation matrix
    matrix = vtk.vtkMatrix4x4()
    transformNode.GetMatrixTransformToParent(matrix)

    # Set the orientation part of the matrix to identity
    for i in range(3):
      for j in range(3):
        if i == j:
          matrix.SetElement(i, j, 1)
        else:
          matrix.SetElement(i, j, 0)

    # Update the transform node
    transformNode.SetMatrixTransformToParent(matrix)

  def setIdentity(self, transformNode):
    identityMatrix = vtk.vtkMatrix4x4()
    identityMatrix.Identity()
    transformNode.SetMatrixTransformToParent(identityMatrix)

  def checkRegistrationResult(self, outputTransform, fiducialVolume, zFrameFiducials):
    # Check the midpoint of each ZFrame fiducial and some points around it for a detected fiducial
    zFrameMidpoints = []
    for zFrameFiducial in zFrameFiducials:
      zFrameMidpoints.append([(zFrameFiducial[0] + zFrameFiducial[3]) / 2, (zFrameFiducial[1] + zFrameFiducial[4]) / 2, (zFrameFiducial[2] + zFrameFiducial[5]) / 2])
    for zFrameMidpoint in zFrameMidpoints:
      zFrameMidpoint = zFrameMidpoint + [1]

      outputMatrix = vtk.vtkMatrix4x4()
      outputTransform.GetMatrixTransformToParent(outputMatrix)
      transformedMidpoint = [0, 0, 0, 1]
      outputMatrix.MultiplyPoint(zFrameMidpoint, transformedMidpoint)

      rasToIjkMatrix = vtk.vtkMatrix4x4()
      fiducialVolume.GetRASToIJKMatrix(rasToIjkMatrix)
      ijkMidpoint = [0, 0, 0, 1]
      rasToIjkMatrix.MultiplyPoint(transformedMidpoint, ijkMidpoint)

      fiducialImageData = fiducialVolume.GetImageData()
      # Check if point is in extent of volume
      extent = fiducialImageData.GetExtent()
      if not (extent[0] <= ijkMidpoint[0] <= extent[1] and extent[2] <= ijkMidpoint[1] <= extent[3] and extent[4] <= ijkMidpoint[2] <= extent[5]):
        print("Fiducial not in extent")
        return False
      # Check point and surrounding points
      fiducialFound = False
      if fiducialImageData.GetScalarComponentAsDouble(int(ijkMidpoint[0]), int(ijkMidpoint[1]), int(ijkMidpoint[2]), 0) > 0: fiducialFound = True
      if fiducialImageData.GetScalarComponentAsDouble(int(ijkMidpoint[0])-2, int(ijkMidpoint[1]), int(ijkMidpoint[2]), 0) > 0: fiducialFound = True
      if fiducialImageData.GetScalarComponentAsDouble(int(ijkMidpoint[0])+2, int(ijkMidpoint[1]), int(ijkMidpoint[2]), 0) > 0: fiducialFound = True
      if fiducialImageData.GetScalarComponentAsDouble(int(ijkMidpoint[0]), int(ijkMidpoint[1])-2, int(ijkMidpoint[2]), 0) > 0: fiducialFound = True
      if fiducialImageData.GetScalarComponentAsDouble(int(ijkMidpoint[0]), int(ijkMidpoint[1])+2, int(ijkMidpoint[2]), 0) > 0: fiducialFound = True
      if fiducialImageData.GetScalarComponentAsDouble(int(ijkMidpoint[0]), int(ijkMidpoint[1]), int(ijkMidpoint[2])-2, 0) > 0: fiducialFound = True
      if fiducialImageData.GetScalarComponentAsDouble(int(ijkMidpoint[0]), int(ijkMidpoint[1]), int(ijkMidpoint[2])+2, 0) > 0: fiducialFound = True
      if not fiducialFound:
        print("Fiducial not found")
        return False
    return True

  # --------------------------------------- Z-Frame Config ---------------------------------------

  def loadZFrameConfig(self, zframeConfigIndex):
    zframeConfig = self.parseZFrameConfig(zframeConfigIndex)

    print(f'Frame Topology: {self.frameTopologyString}')
    print(f'ZFrame Fiducials: {self.zFrameFiducials}')

    self.loadZFrameModel(zframeConfig["zframeModel"])

  # Reads the Z-frame config file. Returns its entry in ZFRAME_CONFIGS.
  def parseZFrameConfig(self, zframeConfigIndex):
    zframeConfig = ZFRAME_CONFIGS[zframeConfigIndex]
    self.zframeConfig = zframeConfig["zframeConfig"]
    zframeConfigFilePath = os.path.join(self.zframeConfigsPath, zframeConfig["configFile"])

    with open(zframeConfigFilePath,"r") as f:
      configFileLines = f.readlines()

    # Parse zFrame configuration file here to identify the dimensions and topology of the zframe
    # Save the origins and diagonal vectors of each of the 3 sides of the zframe in an array
    self.frameTopology = []
    self.zFrameFiducials = []
    for line in configFileLines:
      if line.startswith('Side 1') or line.startswith('Side 2'):
        vec = [float(s) for s in re.findall(r'-?\d+\.?\d*', line)]
        vec.pop(0)
        self.frameTopology.append(vec)
      elif line.startswith('Base'):
        vec = [float(s) for s in re.findall(r'-?\d+\.?\d*', line)]
        self.frameTopology.append(vec)
      elif line.startswith('Fiducial'):
        coords_str = line.split(': ')[1].strip('()\n').replace(' ', '')
        point1_str, point2_str = coords_str.split('),(')
        # Convert each coordinate string to floats
        point1 = [float(x) for x in point1_str.split(',')]
        point2 = [float(x) for x in point2_str.split(',')]
        # Combine into single vector
        vec = point1 + point2
        self.zFrameFiducials.append(vec)

    # Convert frameTopology points to a string, for the sake of passing it as a string argument to ZFrameRegistration
    self.frameTopologyString = ', '.join([str(elem) for elem in self.frameTopology])

    self.zFrameFlipMatrix, self.zFrameFlipAxis = self.findZFrameFlip(self.zFrameFiducials)
    return zframeConfig

  # ------------------------------------------- Flip -------------------------------------------

  def findZFrameFlip(self, zFrameFiducials):
    # A Z-frame can look the same in the image after a 180 degree rotation about one of its axes,
    # so the registration may find either direction. Look for the rotation that maps the set of
    # fiducials onto itself. Returns (vtkMatrix4x4 in Z-frame coordinates, axis name) or (None, None).
    def fiducialSet(fiducials):
      return {frozenset([tuple(np.round(fiducial[0:3], 3)), tuple(np.round(fiducial[3:6], 3))]) for fiducial in fiducials}

    fiducials = np.array(zFrameFiducials, dtype=float)
    for axis, diagonal in [("x", [1, -1, -1]), ("y", [-1, 1, -1]), ("z", [-1, -1, 1])]:
      rotated = fiducials * np.array(diagonal * 2)
      if len(fiducials) > 0 and fiducialSet(rotated) == fiducialSet(fiducials):
        flipMatrix = vtk.vtkMatrix4x4()
        for i in range(3):
          flipMatrix.SetElement(i, i, diagonal[i])
        return flipMatrix, axis
    return None, None

  def getZFrameFlipAxis(self, zframeConfigIndex):
    self.parseZFrameConfig(zframeConfigIndex)
    return self.zFrameFlipAxis

  def flipZFrame(self, transformNode, zframeConfigIndex):
    # Switch the Z-frame transform to the other direction that fits the image. Doing it twice undoes it.
    self.parseZFrameConfig(zframeConfigIndex)
    if self.zFrameFlipMatrix is None:
      raise RuntimeError(f"{ZFRAME_CONFIGS[zframeConfigIndex]['name']} has no ambiguous direction to flip.")
    matrix = vtk.vtkMatrix4x4()
    transformNode.GetMatrixTransformToParent(matrix)
    flippedMatrix = vtk.vtkMatrix4x4()
    vtk.vtkMatrix4x4.Multiply4x4(matrix, self.zFrameFlipMatrix, flippedMatrix)
    transformNode.SetMatrixTransformToParent(flippedMatrix)

  # ---------------------------------------- Z-Frame Pose ----------------------------------------

  def setZFramePose(self, zframePose):
    # zframePose: 4x4 nested list in meters, as in robot_description. Returns the zframe_pose node.
    matrix = vtk.vtkMatrix4x4()
    for i in range(4):
      for j in range(4):
        matrix.SetElement(i, j, zframePose[i][j] * (1000.0 if j == 3 and i < 3 else 1.0))  # m to mm
    transformNode = self.getZFramePoseTransformNode()
    transformNode.SetMatrixTransformFromParent(matrix)
    return transformNode

  def getRobotToRASMatrix(self):
    # base_link to RAS [mm]: ZFrameTransform * inverse(zframe_pose)
    matrix = vtk.vtkMatrix4x4()
    self.getZFramePoseTransformNode().GetMatrixTransformToWorld(matrix)
    return matrix

  def loadZFrameModel(self, zframeModelPath):
    # Z-Frame
    self.removeNodeByName(ZFRAME_MODEL_NAME)
    self.zFrameModelNode = None
    modelPath = os.path.join(self.zframeConfigsPath, zframeModelPath)
    try:
      self.zFrameModelNode = slicer.util.loadModel(modelPath)
    except:
      print(f'Failed to load model from {modelPath}')
    if self.zFrameModelNode:
      self.zFrameModelNode.SetName(ZFRAME_MODEL_NAME)
      modelDisplayNode = self.zFrameModelNode.GetDisplayNode()
      modelDisplayNode.SetColor(0.0,1.0,1.0)
      modelDisplayNode.SetSliceIntersectionThickness(2)
      self.zFrameModelNode.SetDisplayVisibility(True)

  # ----------------------------------------- Masking -----------------------------------------

  def createMaskedVolumeBySize(self, inputVolume, repair):
    loopRegistration = True
    while loopRegistration:
      thresholdPercent = self.thresholdPercentage
      minimumSize = self.fiducialSizeMinimum
      maximumSize = self.fiducialSizeMaximum
      zframeConfig = self.zframeConfig

      # Create segmentation node
      segmentationNode = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLSegmentationNode")
      segmentationNode.CreateDefaultDisplayNodes()
      segmentationNode.SetReferenceImageGeometryParameterFromVolumeNode(inputVolume)

      # Create segment
      segmentId = segmentationNode.GetSegmentation().AddEmptySegment("base")

      # Get access to the segment editor effect
      segmentEditorWidget = slicer.qMRMLSegmentEditorWidget()
      segmentEditorWidget.setMRMLScene(slicer.mrmlScene)
      segmentEditorNode = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLSegmentEditorNode")
      segmentEditorNode.SetOverwriteMode(slicer.vtkMRMLSegmentEditorNode.OverwriteNone)
      segmentEditorWidget.setMRMLSegmentEditorNode(segmentEditorNode)
      segmentEditorWidget.setSegmentationNode(segmentationNode)
      segmentEditorWidget.setSourceVolumeNode(inputVolume)
      segmentEditorWidget.setCurrentSegmentID(segmentId)

      # Thresholding
      segmentEditorWidget.setActiveEffectByName("Threshold")
      effect = segmentEditorWidget.activeEffect()
      segmentEditorWidget.setCurrentSegmentID(segmentId)
      effect.setParameter("MinimumThreshold", int((inputVolume.GetImageData().GetScalarRange()[1]-inputVolume.GetImageData().GetScalarRange()[0]) * thresholdPercent + inputVolume.GetImageData().GetScalarRange()[0]))
      effect.setParameter("MaximumThreshold", int(inputVolume.GetImageData().GetScalarRange()[1]))
      effect.self().onApply()

      # Islands removal
      segmentEditorWidget.setActiveEffectByName("Islands")
      effect = segmentEditorWidget.activeEffect()
      effect.setParameter("Operation", "REMOVE_SMALL_ISLANDS")
      effect.setParameter("MinimumSize", minimumSize)
      effect.self().onApply()

      # Copy
      clonedSegmentId = segmentationNode.GetSegmentation().AddEmptySegment("cloned")
      segmentEditorWidget.setActiveEffectByName("Logical operators")
      effect = segmentEditorWidget.activeEffect()
      segmentEditorWidget.setCurrentSegmentID(clonedSegmentId)
      effect.setParameter("Operation", "COPY")
      effect.setParameter("ModifierSegmentID", segmentId)
      effect.self().onApply()

      # Isolate largest islands
      segmentEditorWidget.setActiveEffectByName("Islands")
      effect = segmentEditorWidget.activeEffect()
      effect.setParameter("MinimumSize", maximumSize)
      effect.self().onApply()

      # Subtract from base segment to leave only islands in size range
      segmentEditorWidget.setActiveEffectByName("Logical operators")
      effect = segmentEditorWidget.activeEffect()
      segmentEditorWidget.setCurrentSegmentID(segmentId)
      effect.setParameter("Operation", "SUBTRACT")
      effect.setParameter("ModifierSegmentID", clonedSegmentId)
      effect.self().onApply()

      segmentationNode.GetSegmentation().RemoveSegment(clonedSegmentId)

      # Remove all islands on the edges of the image
      if self.removeBorderIslands:
        borderVoxels = True
        while borderVoxels:
          tempLabelmapVolume = slicer.mrmlScene.AddNewNodeByClass('vtkMRMLLabelMapVolumeNode', TEMP_LABELMAP_NAME)
          slicer.modules.segmentations.logic().ExportVisibleSegmentsToLabelmapNode(segmentationNode, tempLabelmapVolume, inputVolume)
          tempLabelMapArray = slicer.util.arrayFromVolume(tempLabelmapVolume)
          slicer.mrmlScene.RemoveNode(tempLabelmapVolume)

          mask = np.zeros_like(tempLabelMapArray, dtype=bool)
          margin = int(self.borderMargin)
          mask[:, 0:margin, :] = True
          mask[:, (-margin-1):-1, :] = True
          mask[:, :, 0:margin] = True
          mask[:, :, (-margin-1):-1] = True

          tempLabelMapArray[~mask] = 0
          indices = np.argwhere(tempLabelMapArray == 1)
          if len(indices) <= 0:
            borderVoxels = False
          else:
            segmentEditorWidget.setActiveEffectByName("Islands")
            effect = segmentEditorWidget.activeEffect()
            effect.setParameter("Operation", "REMOVE_SELECTED_ISLAND")
            self.removeSelectedIsland(effect, [indices[0][2], indices[0][1], indices[0][0]])

      # Export segmentation to label map
      self.removeNodeByName(MASKED_LABELMAP_NAME)
      labelMapVolumeNode = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLLabelMapVolumeNode", MASKED_LABELMAP_NAME)
      slicer.modules.segmentations.logic().ExportVisibleSegmentsToLabelmapNode(segmentationNode, labelMapVolumeNode, inputVolume)

      # Clean up
      segmentEditorWidget.setActiveEffectByName("No editing")
      segmentEditorWidget.deleteLater()
      segmentEditorWidget = None
      slicer.mrmlScene.RemoveNode(segmentationNode)
      slicer.mrmlScene.RemoveNode(segmentEditorNode)

      # Count number of Islands and attempt repair if one is missing
      # Does not support 9 fiducial frame
      if repair:
        if not zframeConfig == 'z003':
          loopRegistration = self.countAndRepairFiducials(labelMapVolumeNode)
        else:
          loopRegistration = False
      else:
        loopRegistration = False

    # Convert label map to scalar volume
    scalarVolumeNode = None
    self.removeNodeByName(MASKED_VOLUME_NAME)
    scalarVolumeNode = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLScalarVolumeNode", MASKED_VOLUME_NAME)
    slicer.modules.volumes.logic().CreateScalarVolumeFromVolume(slicer.mrmlScene, scalarVolumeNode, labelMapVolumeNode)
    self.increaseThresholdForRepair = False
    slicer.mrmlScene.RemoveNode(labelMapVolumeNode)

    return scalarVolumeNode

  def cropVolume(self, volumeNode, xSize, ySize):
    imageData = volumeNode.GetImageData()
    dims = imageData.GetDimensions()

    xMargin = (dims[0] - xSize, dims[0] - xSize)
    if xMargin[0] % 2 == 1:
      xMargin = (xMargin[0]//2+1, xMargin[1]//2)
    else:
      xMargin = (xMargin[0]//2, xMargin[1]//2)
    yMargin = (dims[1] - ySize, dims[1] - ySize)
    if yMargin[0] % 2 == 1:
      yMargin = (yMargin[0]//2+1, yMargin[1]//2)
    else:
      yMargin = (yMargin[0]//2, yMargin[1]//2)

    # Create a vtkExtractVOI filter to crop the image data
    extractVoi = vtk.vtkExtractVOI()
    extractVoi.SetInputData(imageData)
    extractVoi.SetVOI(xMargin[0], dims[0] - xMargin[1] - 1, yMargin[0], dims[1] - yMargin[1] - 1, 0, dims[2] - 1)
    extractVoi.Update()
    volumeNode.SetAndObserveImageData(extractVoi.GetOutput())

  def removeSelectedIsland(self, scriptedEffect, ijk):
    # Generate merged labelmap of all visible segments
    selectedSegmentLabelmap = scriptedEffect.selectedSegmentLabelmap()
    # We need to know exactly the value of the segment voxels, apply threshold to make force the selected label value
    labelValue = 1
    backgroundValue = 0
    thresh = vtk.vtkImageThreshold()
    thresh.SetInputData(selectedSegmentLabelmap)
    thresh.ThresholdByLower(0)
    thresh.SetInValue(backgroundValue)
    thresh.SetOutValue(labelValue)
    thresh.SetOutputScalarType(selectedSegmentLabelmap.GetScalarType())
    thresh.Update()

    # Create oriented image data from output
    inputLabelImage = slicer.vtkOrientedImageData()
    inputLabelImage.ShallowCopy(thresh.GetOutput())
    selectedSegmentLabelmapImageToWorldMatrix = vtk.vtkMatrix4x4()
    selectedSegmentLabelmap.GetImageToWorldMatrix(selectedSegmentLabelmapImageToWorldMatrix)
    inputLabelImage.SetImageToWorldMatrix(selectedSegmentLabelmapImageToWorldMatrix)

    pixelValue = inputLabelImage.GetScalarComponentAsFloat(ijk[0], ijk[1], ijk[2], 0)

    try:
      floodFillingFilter = vtk.vtkImageThresholdConnectivity()
      floodFillingFilter.SetInputData(inputLabelImage)
      seedPoints = vtk.vtkPoints()
      origin = inputLabelImage.GetOrigin()
      spacing = inputLabelImage.GetSpacing()
      seedPoints.InsertNextPoint(origin[0] + ijk[0] * spacing[0], origin[1] + ijk[1] * spacing[1], origin[2] + ijk[2] * spacing[2])
      floodFillingFilter.SetSeedPoints(seedPoints)
      floodFillingFilter.ThresholdBetween(pixelValue, pixelValue)

      if pixelValue != 0:  # if clicked on empty part then there is nothing to remove or keep
        floodFillingFilter.SetInValue(1)
        floodFillingFilter.SetOutValue(0)

        floodFillingFilter.Update()
        modifierLabelmap = scriptedEffect.defaultModifierLabelmap()
        modifierLabelmap.DeepCopy(floodFillingFilter.GetOutput())

        scriptedEffect.modifySelectedSegmentByLabelmap(modifierLabelmap, slicer.qSlicerSegmentEditorAbstractEffect.ModificationModeRemove)
    except IndexError:
      print("Island processing failed")

  # -------------------------------------- Fiducial Repair --------------------------------------

  def countAndRepairFiducials(self, labelMapVolumeNode):
    # Returns True if redoing the masking with a different threshold
    if labelMapVolumeNode.GetImageData().GetScalarRange()[1] == 0:
      numberOfSegments = 0
    else:
      segmentationNode = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLSegmentationNode")
      segmentationNode.CreateDefaultDisplayNodes()
      slicer.modules.segmentations.logic().ImportLabelmapToSegmentationNode(labelMapVolumeNode, segmentationNode)

      segmentEditorWidget = slicer.qMRMLSegmentEditorWidget()
      segmentEditorWidget.setMRMLScene(slicer.mrmlScene)
      segmentEditorNode = slicer.mrmlScene.AddNewNodeByClass("vtkMRMLSegmentEditorNode")
      segmentEditorNode.SetOverwriteMode(slicer.vtkMRMLSegmentEditorNode.OverwriteNone)
      segmentEditorWidget.setMRMLSegmentEditorNode(segmentEditorNode)
      segmentEditorWidget.setSegmentationNode(segmentationNode)
      segmentEditorWidget.setSourceVolumeNode(labelMapVolumeNode)

      segmentEditorWidget.setActiveEffectByName("Islands")
      effect = segmentEditorWidget.activeEffect()
      effect.setParameter("Operation", "SPLIT_ISLANDS_TO_SEGMENTS")
      effect.setParameter("MinimumSize", 0)
      effect.self().onApply()

      numberOfSegments = segmentationNode.GetSegmentation().GetNumberOfSegments()

      # Cleanup
      segmentEditorWidget.setActiveEffectByName("No editing")
      slicer.mrmlScene.RemoveNode(segmentationNode)
      slicer.mrmlScene.RemoveNode(segmentEditorNode)
      segmentEditorWidget.deleteLater()
      segmentEditorWidget = None

    # Attempt repair
    result = ""
    print(f'Segments detected: {numberOfSegments}')

    if numberOfSegments > 0:
      # Determine if the image is salvageable
      # Isolate middle slice
      imageData = labelMapVolumeNode.GetImageData()
      centroid = self.findCentroidOfVolume(labelMapVolumeNode)
      middleSlice = int(centroid[2])
      dims = imageData.GetDimensions()
      numpy_array = vtk.util.numpy_support.vtk_to_numpy(imageData.GetPointData().GetScalars())
      numpy_array = numpy_array.reshape(dims[2], dims[1], dims[0])
      numpy_array = numpy_array.transpose(2,1,0)
      slice_array = numpy_array[:, :, middleSlice]

      # Calculate bounding box to see if the dimensions are about right and that there are only 1-2 missing fiducials
      rangeNumber = 15 # how much wiggle room to allow for bounding box
      leftColumn, rightColumn, topRow, bottomRow = self.calculateBoundingBox(slice_array)
      width = (rightColumn - leftColumn) * labelMapVolumeNode.GetSpacing()[0]
      height = (bottomRow - topRow) * labelMapVolumeNode.GetSpacing()[1]
      expectedWidth = abs(self.frameTopology[0][0] - self.frameTopology[2][0])
      expectedHeight = abs(self.frameTopology[0][1] - self.frameTopology[2][1])
      widthCorrect = (expectedWidth - rangeNumber) <= width <= (expectedWidth + rangeNumber)
      heightCorrect = (expectedWidth - rangeNumber) <= width <= (expectedWidth + rangeNumber)  # as in BRP: checks the width again

      if numberOfSegments == 7:
        if widthCorrect and heightCorrect:
          print("7 fiducials detected; bounding box dimensions correct")
          return False
        else:
          print("7 fiducials detected; however, bounding box dimensions are wrong")
      if (numberOfSegments == 6 or numberOfSegments == 5) and widthCorrect and heightCorrect:
        print("5-6 fiducials detected; bounding box dimensions correct; trying to repair")
        result = self.repairMissingFiducial(slice_array, numpy_array, leftColumn, rightColumn, topRow, bottomRow, middleSlice, labelMapVolumeNode)
        if result == "success":
          return False
    if not self.increaseThresholdForRepair:
      if not (self.thresholdPercentage <= THRESHOLD_MINIMUM):
        self.thresholdPercentage = self.thresholdPercentage - 0.01
        print(f'Less than 6 or more than 7 fiducials detected; decreasing threshold percentage to {self.thresholdPercentage}')
        return True
      else:
        self.increaseThresholdForRepair = True
        self.thresholdPercentage = self.defaultThresholdPercentage + 0.02
        print(f'Switching to increasing to {self.thresholdPercentage}')
        return True
    else:
      # Try again with the assumption that the thresholding was too lenient
      if not (self.thresholdPercentage >= (THRESHOLD_MAXIMUM/5)):
        self.thresholdPercentage = self.thresholdPercentage + 0.02
        print(f'Less than 6 or more than 7 fiducials detected; increasing threshold percentage to {self.thresholdPercentage}')
        return True
      else:
        print("Fiducial repair failed")
        self.thresholdPercentage = self.defaultThresholdPercentage
        return False

  def calculateBoundingBox(self, slice_array):
    leftColumn = 0
    rightColumn = slice_array.shape[0]
    topRow = 0
    bottomRow = slice_array.shape[1]
    for row in range(0, slice_array.shape[0]):
      if np.any(slice_array[row,:] > 0):
        leftColumn = row
        break
    for row in range(slice_array.shape[0]-1, -1, -1):
      if np.any(slice_array[row,:] > 0):
        rightColumn = row
        break
    for column in range(0, slice_array.shape[1]):
      if np.any(slice_array[:,column] > 0):
        topRow = column
        break
    for column in range(slice_array.shape[1]-1, -1, -1):
      if np.any(slice_array[:,column] > 0):
        bottomRow = column
        break
    return leftColumn, rightColumn, topRow, bottomRow

  def repairMissingFiducial(self, slice_array, numpy_array, leftColumn, rightColumn, topRow, bottomRow, middleSlice, labelMapVolumeNode):
    # Identify missing fiducial
    # Shrink margins of image
    cropped = slice_array[leftColumn:rightColumn, topRow:bottomRow]

    # Probe array for values to look for missing value
    missingFiducial = 0
    r = 10
    thickness = 8
    adjust = 4
    length = 4
    diagLength = int(math.sqrt(length**2 + length**2))
    # Corners
    # Top Left
    if not np.any(cropped[0:r, 0:r] > 0):
      print("Attempting repair of top left fiducial")
      startLine = (leftColumn + adjust, topRow + adjust, middleSlice - (length//2))
      endLine = (leftColumn + adjust, topRow + adjust, middleSlice + (length//2))
      numpy_array = self.drawThickLine(startLine, endLine, thickness, numpy_array)
      missingFiducial += 1
    # Top Right
    if not np.any(cropped[cropped.shape[0]-r:cropped.shape[0],0:r] > 0):
      print("Attempting repair of top right fiducial")
      startLine = (leftColumn + cropped.shape[0] - adjust, topRow + adjust, middleSlice - (length//2))
      endLine = (leftColumn + cropped.shape[0] - adjust, topRow + adjust, middleSlice + (length//2))
      numpy_array = self.drawThickLine(startLine, endLine, thickness, numpy_array)
      missingFiducial += 1
    # Bottom Left
    if not np.any(cropped[0:r,cropped.shape[1]-r:cropped.shape[1]] > 0):
      print("Attempting repair of bottom left fiducial")
      startLine = (leftColumn + adjust, topRow + cropped.shape[1] - adjust, middleSlice - (length//2))
      endLine = (leftColumn + adjust, topRow + cropped.shape[1] - adjust, middleSlice + (length//2))
      numpy_array = self.drawThickLine(startLine, endLine, thickness, numpy_array)
      missingFiducial += 1
    # Bottom Right
    if not np.any(cropped[cropped.shape[0]-r:cropped.shape[0],cropped.shape[1]-r:cropped.shape[1]] > 0):
      print("Attempting repair of bottom right fiducial")
      startLine = (leftColumn + cropped.shape[0] - adjust, topRow + cropped.shape[1] - adjust, middleSlice - (length//2))
      endLine = (leftColumn + cropped.shape[0] - adjust, topRow + cropped.shape[1] - adjust, middleSlice + (length//2))
      numpy_array = self.drawThickLine(startLine, endLine, thickness, numpy_array)
      missingFiducial += 1

    # Sides
    # Middle Left
    if not np.any(cropped[0:r, cropped.shape[1]//2-r//2:cropped.shape[1]//2+r//2] > 0):
      print("Attempting repair of middle left fiducial")
      startLine = (leftColumn + adjust, topRow + cropped.shape[1]//2 - (diagLength//2), middleSlice - (diagLength//2))
      endLine = (leftColumn + adjust, topRow + cropped.shape[1]//2 + (diagLength//2), middleSlice + (diagLength//2))
      numpy_array = self.drawThickLine(startLine, endLine, thickness, numpy_array)
      missingFiducial += 1
    # Middle Top
    if not np.any(cropped[cropped.shape[0]//2-r//2:cropped.shape[0]//2+r//2, 0:r] > 0):
      print("Attempting repair of middle top fiducial")
      startLine = (leftColumn + cropped.shape[0]//2 + (diagLength//2), topRow + adjust, middleSlice - (diagLength//2))
      endLine = (leftColumn + cropped.shape[0]//2 - (diagLength//2), topRow + adjust, middleSlice + (diagLength//2))
      numpy_array = self.drawThickLine(startLine, endLine, thickness, numpy_array)
      missingFiducial += 1
    # Middle Right
    if not np.any(cropped[cropped.shape[0]-r:cropped.shape[0], cropped.shape[1]//2-r//2:cropped.shape[1]//2+r//2] > 0):
      print("Attempting repair of middle right fiducial")
      startLine = (leftColumn + cropped.shape[0] - adjust, topRow + cropped.shape[1]//2 + (diagLength//2), middleSlice - (diagLength//2))
      endLine = (leftColumn + cropped.shape[0] - adjust, topRow +  cropped.shape[1]//2 - (diagLength//2), middleSlice + (diagLength//2))
      numpy_array = self.drawThickLine(startLine, endLine, thickness, numpy_array)
      missingFiducial += 1

    if 2 >= missingFiducial >= 1:
      imageData = self.numpy_to_vtk_image_data(numpy_array)
      labelMapVolumeNode.SetAndObserveImageData(imageData)
      return "success"
    else:
      return "anomaly"

  def drawThickLine(self, start, end, thickness, numpy_array):
    # To draw synthetic fiducials for fiducial image repair. Installed on first use, as in BRP.
    try:
      from skimage.draw import line_nd
    except ImportError:
      slicer.util.pip_install('scikit-image')
      from skimage.draw import line_nd
    for dx in range(-thickness//2, thickness//2+1):
      for dy in range(-thickness//2, thickness//2+1):
        for dz in range(-thickness//2, thickness//2+1):
          rr, cc, zz = line_nd([start[0]+dx, start[1]+dy, start[2]+dz], [end[0]+dx, end[1]+dy, end[2]+dz], endpoint=True)
          numpy_array[rr, cc, zz] = 1
    return numpy_array

  def findCentroidOfVolume(self, inputVolume):
    imageData = inputVolume.GetImageData()
    dimensions = imageData.GetDimensions()
    # Convert vtkImageData to numpy array
    voxels = vtk.util.numpy_support.vtk_to_numpy(imageData.GetPointData().GetScalars())
    voxels = voxels.reshape(dimensions, order='F')
    # Calculate the center of mass
    indices = np.indices(dimensions).reshape(3, -1)
    center_of_mass = np.average(indices, axis=1, weights=voxels.ravel())
    return center_of_mass

  # ----------------------------------------- Display -----------------------------------------

  def focusSliceWindowsOnVolume(self, volumeNode):
    layoutManager = slicer.app.layoutManager()
    if layoutManager is None:
      return
    for sliceViewName in ["Red", "Green", "Yellow"]:
      sliceWidget = layoutManager.sliceWidget(sliceViewName)
      if sliceWidget:
        sliceWidget.sliceLogic().GetSliceCompositeNode().SetBackgroundVolumeID(volumeNode.GetID())

  def displayRegistrationVolume(self):
    volumeNode = slicer.mrmlScene.GetFirstNodeByName(MASKED_VOLUME_NAME)
    if not volumeNode:
      return
    volRenLogic = slicer.modules.volumerendering.logic()
    displayNode = volRenLogic.CreateDefaultVolumeRenderingNodes(volumeNode)
    displayNode.SetVisibility(True)

    # Rotate 3D view to show
    layoutManager = slicer.app.layoutManager()
    if layoutManager is None or layoutManager.threeDWidget(0) is None:
      return
    threeDView = layoutManager.threeDWidget(0).threeDView()
    threeDView.resetFocalPoint()
    threeDView.resetCamera()

    cameraNode = threeDView.cameraNode()
    cameraNode.SetPosition([300,300,-300])
    cameraNode.SetViewUp([0,1,0])
    cameraNode.ResetClippingRange()


# ------------------------------------------ Z-Frame Pose ------------------------------------------

def parseZFramePoseValue(value):
  # "r00 r01 r02 x ... 0 0 0 1" (row-major) to a 4x4 nested list
  numbers = [float(number) for number in value.split()]
  if len(numbers) != 16:
    raise ValueError(f"zframe_pose has {len(numbers)} numbers instead of 16")
  return [numbers[4*i:4*i + 4] for i in range(4)]

def parseRobotDescriptionZFramePose(robotDescription):
  # zframe_pose from <custom_parameters> in robot_description, or None if it has none
  import xml.etree.ElementTree as ET
  element = ET.fromstring(robotDescription).find("custom_parameters/zframe_pose")
  if element is None or element.get("value") is None:
    return None
  return parseZFramePoseValue(element.get("value"))
