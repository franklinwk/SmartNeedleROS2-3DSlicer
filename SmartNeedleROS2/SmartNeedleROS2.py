"""Needle visualization from SlicerROS2 PoseArray messages (ROS meters)."""
import math
import time
import uuid
import json
import qt
import vtk
import slicer
from slicer.ScriptedLoadableModule import (
    ScriptedLoadableModule, ScriptedLoadableModuleWidget,
    ScriptedLoadableModuleLogic, ScriptedLoadableModuleTest)


class SmartNeedleROS2(ScriptedLoadableModule):
    def __init__(self, parent):
        super().__init__(parent)
        parent.title = 'Smart Needle ROS2'
        parent.categories = ['IGT']
        parent.dependencies = ['ROS2']
        parent.contributors = ['Mariana Bernardes (BWH)']
        parent.helpText = ('Receive needle PoseArray data through SlicerROS2. '
                           'ROS positions must be meters; SlicerROS2 converts to mm.')
        parent.acknowledgementText = 'Based on the SmartNeedleIGTL workflow.'


class SmartNeedleROS2Logic(ScriptedLoadableModuleLogic):
    def __init__(self):
        super().__init__()
        self.rosNode = self.subscriber = None
        self.lastCount = 0
        self.lastReceipt = None
        self.metadata = {}
        self.model = slicer.mrmlScene.AddNewNodeByClass('vtkMRMLModelNode', 'ROS2NeedleModel')
        self.model.CreateDefaultDisplayNodes()
        self.model.GetDisplayNode().SetColor(0.678, 0.847, 0.902)
        self.model.GetDisplayNode().SetVisibility2D(True)
        self.model.SetDisplayVisibility(False)
        self.points = vtk.vtkPoints()
        self.parentTransform = None

    def start(self, topic, frame):
        self.stop()
        if not topic.strip() or not frame.strip():
            raise ValueError('Topic and expected frame are required')
        self.expectedFrame = frame.strip()
        self.topic = topic.strip()
        self.rosNode = slicer.mrmlScene.AddNewNodeByClass('vtkMRMLROS2NodeNode')
        try:
            self.rosNode.Create('smart_needle_ros2_' + uuid.uuid4().hex[:8])
            self.subscriber = self.rosNode.CreateAndAddSubscriberNode('PoseArray', self.topic)
            if self.subscriber is None:
                raise RuntimeError('SlicerROS2 PoseArray subscriber is unavailable')
        except Exception:
            self.stop()
            raise
        self.lastCount = 0
        self.lastReceipt = None
        self.metadata = {}
        self.model.SetDisplayVisibility(False)

    def stop(self):
        if self.rosNode is not None:
            if self.subscriber is not None:
                self.rosNode.RemoveAndDeleteSubscriberNode(self.topic)
            slicer.mrmlScene.RemoveNode(self.rosNode)
        self.rosNode = self.subscriber = None
        self.lastReceipt = None
        self.model.SetDisplayVisibility(False)

    def poll(self):
        if self.subscriber is None:
            return 'Stopped'
        count = self.subscriber.GetNumberOfMessages()
        if count != self.lastCount:
            self.lastCount = count
            try:
                self.consume(self.subscriber.GetLastMessage())
                self.lastReceipt = time.monotonic()
            except Exception:
                self.lastReceipt = None
                self.model.SetDisplayVisibility(False)
                raise
        if self.lastReceipt is None:
            return 'Waiting for shape…'
        age = time.monotonic() - self.lastReceipt
        if age > 2.0:
            self.model.SetDisplayVisibility(False)
            return f'Stale: no new shape for {age:.1f} s (hidden)'
        return f'Receiving — {self.metadata["points"]} points; frame: {self.metadata["frame"]}'

    def consume(self, message):
        header = message.GetHeader()
        frame = header.GetFrameId()
        if frame != self.expectedFrame:
            raise ValueError(f'Expected frame {self.expectedFrame!r}, received {frame!r}')
        poses = message.GetPoses()
        if len(poses) < 2:
            raise ValueError('Shape needs at least two poses')
        points = vtk.vtkPoints()
        for matrix in poses:
            # SlicerROS2 has already converted ROS meters to Slicer millimeters.
            xyz = [matrix.GetElement(i, 3) for i in range(3)]
            if not all(math.isfinite(v) for v in xyz):
                raise ValueError('Shape contains non-finite coordinates')
            points.InsertNextPoint(*xyz)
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
        self.model.SetAndObservePolyData(geometry)
        self.model.SetDisplayVisibility(True)
        self.points = points
        stamp = header.GetStamp()
        self.metadata = {'frame': frame, 'points': len(poses),
                         'stamp': f'{stamp.GetSec()}.{stamp.GetNanosec():09d}',
                         'tip_local_mm': list(points.GetPoint(points.GetNumberOfPoints()-1))}
        self.model.SetAttribute('SmartNeedleROS2.Header', json.dumps(self.metadata))

    def setParentTransform(self, node):
        self.parentTransform = node
        self.model.SetAndObserveTransformNodeID(node.GetID() if node else None)

    def snapshot(self):
        if self.lastReceipt is None or time.monotonic() - self.lastReceipt > 2.0:
            raise ValueError('Receive a fresh valid shape before saving a snapshot')
        node = slicer.mrmlScene.AddNewNodeByClass('vtkMRMLModelNode', 'ROS2NeedleSnapshot')
        node.CreateDefaultDisplayNodes()
        poly = vtk.vtkPolyData()
        poly.DeepCopy(self.model.GetPolyData())
        node.SetAndObservePolyData(poly)
        node.GetDisplayNode().SetColor(1.0, 0.8, 0.2)
        node.SetAttribute('SmartNeedleROS2.Header', json.dumps(self.metadata))
        node.SetAndObserveTransformNodeID(self.model.GetTransformNodeID())
        if node.GetParentTransformNode():
            slicer.vtkSlicerTransformLogic().hardenTransform(node)
        return node


class SmartNeedleROS2Widget(ScriptedLoadableModuleWidget):
    def setup(self):
        super().setup()
        self.logic = SmartNeedleROS2Logic()
        form = qt.QFormLayout()
        self.layout.addLayout(form)
        self.topic = qt.QLineEdit('/needle/state/current_shape')
        self.frame = qt.QLineEdit('needle_base')
        form.addRow('Shape topic:', self.topic)
        form.addRow('Expected frame:', self.frame)
        self.transform = slicer.qMRMLNodeComboBox()
        self.transform.nodeTypes = ['vtkMRMLLinearTransformNode']
        self.transform.noneEnabled = True
        self.transform.addEnabled = False
        self.transform.removeEnabled = False
        self.transform.setMRMLScene(slicer.mrmlScene)
        self.transform.setToolTip('Optional needle_base-to-Slicer-world transform. No transform means local needle-base display.')
        form.addRow('Display parent transform:', self.transform)
        self.transform.connect('currentNodeChanged(vtkMRMLNode*)', self.logic.setParentTransform)
        self.button = qt.QPushButton('Start')
        self.button.connect('clicked()', self.toggle)
        form.addRow(self.button)
        self.copy = qt.QPushButton('Save shape snapshot')
        self.copy.connect('clicked()', self.snapshot)
        form.addRow(self.copy)
        self.status = qt.QLabel('Stopped — ROS input in meters; display in mm')
        self.status.wordWrap = True
        form.addRow(self.status)
        self.tip = qt.QLabel('Tip: —')
        form.addRow(self.tip)
        self.layout.addStretch(1)
        self.timer = qt.QTimer()
        self.timer.setInterval(50)
        self.timer.connect('timeout()', self.update)
        self.closeObserver = slicer.mrmlScene.AddObserver(slicer.mrmlScene.StartCloseEvent, self.onClose)

    def toggle(self):
        if self.logic.subscriber is not None:
            self.stop()
            return
        try:
            self.logic.start(self.topic.text, self.frame.text)
            self.button.text = 'Stop'
            self.topic.enabled = self.frame.enabled = False
            self.timer.start()
        except Exception as error:
            self.status.text = str(error)

    def update(self):
        try:
            self.status.text = self.logic.poll()
            if self.logic.metadata:
                data = self.logic.metadata
                self.tip.text = 'Tip in %s [mm]: %.2f, %.2f, %.2f\nStamp: %s' % (
                    data['frame'], *data['tip_local_mm'], data['stamp'])
        except Exception as error:
            self.status.text = str(error)

    def stop(self):
        self.timer.stop()
        self.logic.stop()
        self.button.text = 'Start'
        self.topic.enabled = self.frame.enabled = True
        self.status.text = 'Stopped'
        self.tip.text = 'Tip: —'

    def snapshot(self):
        try:
            self.logic.snapshot()
        except Exception as error:
            slicer.util.errorDisplay(str(error))

    def onClose(self, caller, event):
        self.stop()
        self.button.enabled = False
        self.status.text = 'Scene closed. Reload this module before restarting.'

    def cleanup(self):
        self.stop()
        slicer.mrmlScene.RemoveObserver(self.closeObserver)


class SmartNeedleROS2Test(ScriptedLoadableModuleTest):
    def runTest(self):
        self.test_shape()

    def test_shape(self):
        logic = SmartNeedleROS2Logic()
        logic.expectedFrame = 'needle_base'
        # Generated SlicerROS2 wrapper exposes already-converted mm matrices.
        import types
        stamp = types.SimpleNamespace(GetSec=lambda: 42, GetNanosec=lambda: 123)
        header = types.SimpleNamespace(GetFrameId=lambda: 'needle_base', GetStamp=lambda: stamp)
        base, tip = vtk.vtkMatrix4x4(), vtk.vtkMatrix4x4()
        tip.SetElement(2, 3, 100.0)
        message = types.SimpleNamespace(GetHeader=lambda: header, GetPoses=lambda: (base, tip))
        logic.consume(message)
        self.assertEqual(logic.metadata['tip_local_mm'], [0., 0., 100.])
        self.assertGreater(logic.model.GetPolyData().GetNumberOfPoints(), 0)
        logic.lastReceipt = time.monotonic()
        snapshot = logic.snapshot()
        tip.SetElement(2, 3, 200.)
        logic.consume(message)
        self.assertAlmostEqual(snapshot.GetPolyData().GetBounds()[5], 100.)
        logic.expectedFrame = 'wrong_frame'
        with self.assertRaises(ValueError):
            logic.consume(message)
        logic.stop()
        slicer.mrmlScene.RemoveNode(snapshot)
        slicer.mrmlScene.RemoveNode(logic.model)
