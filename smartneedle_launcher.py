#!/usr/bin/env python3
"""SmartNeedle Launcher: starts and stops the parts of the SmartNeedle system.

  - 3D Slicer with SlicerROS2 and the SmartNeedle modules
  - The SmartTemplate robot (smart_template_cpp robot.launch.py)
  - A simulated FBG needle (mock interrogator stream of FBGS-ROS2-pipeline)
  - The FBG shape pipeline (fbg_shape_pipeline_cpp fbg_shape_pipeline.launch.py)
  - Needle trajectory control (trajcontrol_cpp trajcontrol.launch.py)

Each part runs in its own terminal-like process with the workspace that build.sh made
(smartneedle_setup.bash), and its output is shown in its own tab. Stop sends Ctrl+C to the
whole part (all of its processes), then stronger signals if it does not stop.

Run with: python3 smartneedle_launcher.py   (no need to source ROS first)
"""
import os
import re
import shlex
import signal
import subprocess
import sys
import time

from PyQt5 import QtCore, QtGui, QtWidgets

BRINGUP_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_WORKSPACE = os.path.expanduser("~/sn_build_ws")
DEFAULT_SLICER_ROS2_INSTALL = os.path.expanduser("~/slicer_ros2/slicer_ros2_module/install")
SETUP_FILE = "smartneedle_setup.bash"  # written by build.sh in the workspace
MOCK_TOOLS_DIR = "src/FBGS-ROS2-pipeline/ros2_fbg_shape_pipeline_cpp/tools"  # in the workspace

# Robot options (smart_template_description): first = default
NEEDLE_TYPES = ["smartneedle", "default", "stylet", "biopsygun"]
ZFRAME_CONFIGS = ["new", "default", "test", "old"]
RECONSTRUCTION_MODES = ["spatial", "legacy"]
MOCK_REACTIVE = "Reactive: bends as it is inserted"   # mock_fbg_stream_server_reactive.py
MOCK_PATTERN = "Repeating pattern"                    # mock_fbg_stream_server.py

SLICER_LOG_FILE = os.path.expanduser("~/.cache/smartneedle_launcher/slicer.log")
STOP_SIGNALS = [(signal.SIGINT, 10.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)]  # signal, then wait [s]
LOG_LINES = 5000
ANSI_ESCAPE = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]")
STATUS_COLORS = {"Stopped": "#808080", "Running": "#4CAF50", "Stopping…": "#F0A030", "Failed": "#E05050",
                 "Error": "#E05050"}
# ros2 launch reports a node that crashed while the rest of the launch keeps running
NODE_DIED = re.compile(r"\[ERROR\] \[[^\]]+\]: process has died")


class Component(QtCore.QObject):
  """One part of the system: a shell command in its own process group, with its output.

  A detached part (3D Slicer) is only launched: the user closes it, and it keeps running when the
  launcher closes. Its output goes to logFile, which the launcher reads, instead of a pipe that
  would break when the launcher closes."""

  changed = QtCore.pyqtSignal()
  output = QtCore.pyqtSignal(str)

  def __init__(self, name, parent=None, logFile=None):
    super().__init__(parent)
    self.name = name
    self.logFile = logFile
    self.detached = logFile is not None
    self.process = None
    self.notifier = None
    self.logReader = None
    self.status = "Stopped"
    self.stopRequested = False
    self.stopSteps = []
    self.stopDeadline = 0.0
    self.pollTimer = QtCore.QTimer(self)
    self.pollTimer.setInterval(200)
    self.pollTimer.timeout.connect(self.poll)

  @property
  def running(self):
    return self.process is not None

  def start(self, script, environment):
    if self.running:
      return
    self.output.emit(f"\n$ {script}\n")
    # start_new_session: a process group of its own, so that Stop reaches all of its processes
    # (and a detached part is not stopped with the launcher)
    if self.detached:
      os.makedirs(os.path.dirname(self.logFile), exist_ok=True)
      with open(self.logFile, "wb") as output:
        self.process = subprocess.Popen(["bash", "-c", script], stdin=subprocess.DEVNULL, stdout=output,
                                        stderr=subprocess.STDOUT, env=environment, start_new_session=True)
      self.logReader = open(self.logFile, "rb")
    else:
      self.process = subprocess.Popen(["bash", "-c", script], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                      stderr=subprocess.STDOUT, env=environment, start_new_session=True)
      os.set_blocking(self.process.stdout.fileno(), False)
      self.notifier = QtCore.QSocketNotifier(self.process.stdout.fileno(), QtCore.QSocketNotifier.Read, self)
      self.notifier.activated.connect(self.readOutput)
    self.stopRequested = False
    self.setStatus("Running")
    self.pollTimer.start()

  def stop(self):
    if not self.running or self.stopRequested:
      return
    self.stopRequested = True
    self.stopSteps = list(STOP_SIGNALS)
    self.setStatus("Stopping…")
    self.nextStopSignal()

  def nextStopSignal(self):
    if not self.stopSteps:
      return
    sig, wait = self.stopSteps.pop(0)
    self.output.emit(f"\n[launcher] Sending {sig.name}\n")
    try:
      os.killpg(self.process.pid, sig)
    except ProcessLookupError:
      pass
    self.stopDeadline = time.monotonic() + wait

  def readOutput(self):
    if self.logReader is not None:
      data = self.logReader.read()  # what the detached part wrote since the last read
      if not data:
        return
    else:
      try:
        data = os.read(self.process.stdout.fileno(), 65536)
      except (BlockingIOError, InterruptedError):
        return
      except OSError:
        data = b""
      if not data:
        self.notifier.setEnabled(False)  # end of output; poll() notices the exit
        return
    text = ANSI_ESCAPE.sub("", data.decode(errors="replace"))
    self.output.emit(text)
    if not self.stopRequested and self.status == "Running" and NODE_DIED.search(text):
      self.setStatus("Error")  # still running, without the node that died: see the log

  def poll(self):
    if self.process is None:
      return
    code = self.process.poll()
    if self.logReader is not None:
      self.readOutput()
    if code is None:
      if self.stopRequested and time.monotonic() > self.stopDeadline:
        self.nextStopSignal()
      return
    # Exited: read what is left, then clean up. Other processes of its group may still run
    # (e.g. after the main one crashed): stop them too.
    if self.notifier is not None and self.notifier.isEnabled():
      self.readOutput()
    try:
      os.killpg(self.process.pid, signal.SIGTERM)
    except (ProcessLookupError, PermissionError):
      pass
    if self.notifier is not None:
      self.notifier.setEnabled(False)
      self.process.stdout.close()
    if self.logReader is not None:
      self.logReader.close()
    self.process = None
    self.notifier = None
    self.logReader = None
    self.pollTimer.stop()
    # A launch whose node died can still exit with 0 (e.g. SlicerROS2's, when Slicer crashes)
    failed = not self.stopRequested and (code != 0 or self.status == "Error")
    self.output.emit(f"\n[launcher] Exited with code {code}\n")
    self.setStatus("Failed" if failed else "Stopped")

  def setStatus(self, status):
    self.status = status
    self.changed.emit()


class LauncherWindow(QtWidgets.QMainWindow):
  def __init__(self):
    super().__init__()
    self.setWindowTitle("SmartNeedle Launcher")
    self.settings = QtCore.QSettings("SmartNeedle", "SmartNeedleLauncher")
    self.components = {}
    self.componentWidgets = {}  # name -> (group box, start button, status label, option widgets)
    self.checkableKeys = {}     # name -> settings key of the group's check box, or None
    self.logs = {}

    central = QtWidgets.QWidget()
    self.setCentralWidget(central)
    layout = QtWidgets.QVBoxLayout(central)
    splitter = QtWidgets.QSplitter(QtCore.Qt.Vertical)
    layout.addWidget(splitter)

    controls = QtWidgets.QWidget()
    controlsLayout = QtWidgets.QVBoxLayout(controls)
    controlsLayout.setContentsMargins(0, 0, 0, 0)
    scroll = QtWidgets.QScrollArea()
    scroll.setWidgetResizable(True)
    scroll.setWidget(controls)
    splitter.addWidget(scroll)

    self.logTabs = QtWidgets.QTabWidget()
    splitter.addWidget(self.logTabs)
    splitter.setStretchFactor(0, 3)
    splitter.setStretchFactor(1, 2)

    # ------------------------------------------------------------------ Start / Stop all
    allLayout = QtWidgets.QHBoxLayout()
    self.startAllButton = QtWidgets.QPushButton("Start All")
    self.startAllButton.setToolTip("Start every part that is not running (the simulated needle only if it is checked)")
    self.startAllButton.clicked.connect(self.startAll)
    self.stopAllButton = QtWidgets.QPushButton("Stop All")
    self.stopAllButton.clicked.connect(self.stopAll)
    for button, color in [(self.startAllButton, "#2E7D32"), (self.stopAllButton, "#B22222")]:
      button.setMinimumHeight(36)
      button.setStyleSheet(f"QPushButton {{background-color: {color}; color: white; font-weight: bold}}"
                           "QPushButton:disabled {background-color: #5A5A5A; color: #A0A0A0}")
      allLayout.addWidget(button)
    controlsLayout.addLayout(allLayout)

    # ------------------------------------------------------------------ 3D Slicer
    self.addComponent(controlsLayout, "slicer", "3D Slicer (SlicerROS2)", [],
                      "3D Slicer with SlicerROS2, SmartNeedleROS2 and ZFrameRegistrationScripted. "
                      "Close it from its own window: it stays open when the launcher closes.",
                      startText="Launch", logFile=SLICER_LOG_FILE)

    # ------------------------------------------------------------------ Robot
    self.needleTypeBox = self.comboBox(NEEDLE_TYPES, "robot/needle_type")
    self.zframeConfigBox = self.comboBox(ZFRAME_CONFIGS, "robot/zframe_config")
    self.mockHardwareBox = self.checkBox("Simulated robot hardware", "robot/mock_hardware", True,
                                         "Unchecked: connect to the real robot")
    self.robotGuiBox = self.checkBox("SmartTemplate GUI", "robot/gui", False, "Also open the robot's own rqt GUI")
    self.addComponent(controlsLayout, "robot", "SmartTemplate Robot",
                      [("Needle Type:", self.needleTypeBox), ("Z-Frame Config:", self.zframeConfigBox),
                       (None, self.mockHardwareBox), (None, self.robotGuiBox)],
                      "smart_template_cpp robot.launch.py")

    # ------------------------------------------------------------------ Simulated FBG needle
    self.mockTypeBox = self.comboBox([MOCK_REACTIVE, MOCK_PATTERN], "mock/type")
    self.mockTypeBox.setToolTip("Reactive: mock_fbg_stream_server_reactive.py, a needle in tissue that bends from the "
                                "skin entry as the robot inserts it. Repeating pattern: mock_fbg_stream_server.py.")
    self.bendingBox = self.doubleSpinBox("mock/curvature_per_m", 3, 0.0, 20.0, 0.1, " 1/m",
                                         "Bending strength: curvature of the needle's path in the tissue "
                                         "(--curvature-per-m). 1.0: about 1.4 mm at 60 mm in the tissue; 0: straight")
    self.mockTypeBox.currentIndexChanged.connect(self.updateOptions)
    self.addComponent(controlsLayout, "mock", "Simulated FBG Needle",
                      [("Stream:", self.mockTypeBox), ("Bending:", self.bendingBox)],
                      "Stands in for the FBG interrogator, on the port of the FBG shape pipeline. "
                      "With the real needle, do not start it: uncheck it so that Start All skips it, "
                      "and set the interrogator's address and port in FBG Shape Pipeline.",
                      checkableKey="mock/enabled")

    # ------------------------------------------------------------------ FBG shape pipeline
    self.tcpHostBox = self.lineEdit("pipeline/tcp_host", "127.0.0.1",
                                    "Address of the FBG interrogator (127.0.0.1 for the simulated needle)")
    self.tcpPortBox = self.spinBox("pipeline/tcp_port", 50012, 1, 65535, "",
                                   "Port of the FBG interrogator stream (the simulated needle listens on it)")
    self.reconstructionBox = self.comboBox(RECONSTRUCTION_MODES, "pipeline/reconstruction_mode")
    self.reconstructionBox.setToolTip("spatial: fitted model for the real needle. "
                                      "legacy: integrates the sensor curvatures, exact for the simulated needle.")
    self.addComponent(controlsLayout, "pipeline", "FBG Shape Pipeline",
                      [("Interrogator Address:", self.tcpHostBox), ("Interrogator Port:", self.tcpPortBox),
                       ("Reconstruction:", self.reconstructionBox)],
                      "fbg_shape_pipeline_cpp fbg_shape_pipeline.launch.py")

    # ------------------------------------------------------------------ Trajectory control
    self.insertionStepBox = self.doubleSpinBox("trajcontrol/insertion_step", 5.0, 0.5, 50.0, 0.5, " mm",
                                               "Length of each insertion step")
    self.addComponent(controlsLayout, "trajcontrol", "Trajectory Control",
                      [("Insertion Step:", self.insertionStepBox)], "trajcontrol_cpp trajcontrol.launch.py")

    # ------------------------------------------------------------------ Settings and build
    settingsBox = QtWidgets.QGroupBox("Settings")
    settingsLayout = QtWidgets.QFormLayout(settingsBox)
    self.workspaceBox = self.pathEdit("settings/workspace", DEFAULT_WORKSPACE,
                                      "Workspace that build.sh built (with smartneedle_setup.bash)")
    settingsLayout.addRow("Workspace:", self.workspaceBox)
    self.slicerRos2Box = self.pathEdit("settings/slicer_ros2_install", DEFAULT_SLICER_ROS2_INSTALL,
                                       "install folder of the SlicerROS2 (slicer_ros2_module) build")
    settingsLayout.addRow("SlicerROS2 Install:", self.slicerRos2Box)
    self.domainIdBox = self.lineEdit("settings/ros_domain_id", "",
                                     "ROS_DOMAIN_ID for every part (empty: as in the terminal the launcher started from). "
                                     "Parts can only talk to each other with the same ID.")
    self.domainIdBox.setValidator(QtGui.QIntValidator(0, 232))
    self.domainIdBox.setPlaceholderText(os.environ.get("ROS_DOMAIN_ID", "default (0)"))
    settingsLayout.addRow("ROS Domain ID:", self.domainIdBox)
    controlsLayout.addWidget(settingsBox)
    self.addComponent(controlsLayout, "build", "Build", [],
                      "Download missing repositories and build the workspace (build.sh). "
                      "The first time on a new computer, run ./build.sh --install-deps in a terminal instead.",
                      startText="Build", allowStartAll=False)
    controlsLayout.addStretch(1)

    scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
    self.splitter = splitter
    self.resize(820, 1100)
    splitter.setSizes([controls.sizeHint().height(), 300])  # the controls whole, the logs below
    geometry = self.settings.value("window/geometry")
    if geometry is not None:
      self.restoreGeometry(geometry)
    splitterState = self.settings.value("window/splitter")
    if splitterState is not None:
      splitter.restoreState(splitterState)
    self.updateOptions()

  # ------------------------------------------------------------------ UI helpers

  def comboBox(self, items, key):
    box = QtWidgets.QComboBox()
    box.addItems(items)
    value = self.settings.value(key, items[0])
    if value in items:
      box.setCurrentText(value)
    box.currentTextChanged.connect(lambda text: self.settings.setValue(key, text))
    return box

  def checkBox(self, text, key, default, toolTip=""):
    box = QtWidgets.QCheckBox(text)
    box.setChecked(self.settings.value(key, default, type=bool))
    box.setToolTip(toolTip)
    box.toggled.connect(lambda checked: self.settings.setValue(key, checked))
    return box

  def doubleSpinBox(self, key, default, minimum, maximum, step, suffix, toolTip=""):
    box = QtWidgets.QDoubleSpinBox()
    box.setRange(minimum, maximum)
    box.setSingleStep(step)
    box.setDecimals(2)
    box.setSuffix(suffix)
    box.setValue(self.settings.value(key, default, type=float))
    box.setToolTip(toolTip)
    box.valueChanged.connect(lambda value: self.settings.setValue(key, value))
    return box

  def spinBox(self, key, default, minimum, maximum, suffix, toolTip=""):
    box = QtWidgets.QSpinBox()
    box.setRange(minimum, maximum)
    box.setSuffix(suffix)
    box.setValue(self.settings.value(key, default, type=int))
    box.setToolTip(toolTip)
    box.valueChanged.connect(lambda value: self.settings.setValue(key, value))
    return box

  def lineEdit(self, key, default, toolTip=""):
    box = QtWidgets.QLineEdit(self.settings.value(key, default))
    box.setToolTip(toolTip)
    box.textChanged.connect(lambda text: self.settings.setValue(key, text))
    return box

  def pathEdit(self, key, default, toolTip=""):
    widget = QtWidgets.QWidget()
    layout = QtWidgets.QHBoxLayout(widget)
    layout.setContentsMargins(0, 0, 0, 0)
    edit = self.lineEdit(key, default, toolTip)
    browse = QtWidgets.QPushButton("…")
    browse.setFixedWidth(30)
    browse.clicked.connect(lambda: self.browseFolder(edit))
    layout.addWidget(edit)
    layout.addWidget(browse)
    widget.text = edit.text
    widget.setText = edit.setText
    return widget

  def browseFolder(self, edit):
    folder = QtWidgets.QFileDialog.getExistingDirectory(self, "Select Folder", edit.text())
    if folder:
      edit.setText(folder)

  def addComponent(self, layout, name, title, options, description, checkableKey=None, startText="Start",
                   allowStartAll=True, logFile=None):
    component = Component(title, self, logFile)
    component.allowStartAll = allowStartAll
    component.startText = startText
    self.components[name] = component

    box = QtWidgets.QGroupBox(title)
    box.setToolTip(description)
    if checkableKey:
      box.setCheckable(True)
      box.setChecked(self.settings.value(checkableKey, True, type=bool))
      box.toggled.connect(lambda checked: self.settings.setValue(checkableKey, checked))
      box.toggled.connect(self.updateOptions)
    boxLayout = QtWidgets.QHBoxLayout(box)
    form = QtWidgets.QFormLayout()
    description = QtWidgets.QLabel(description)
    description.setWordWrap(True)
    description.setStyleSheet("color: gray")
    form.addRow(description)
    optionWidgets = []
    for label, widget in options:
      if label is None:
        form.addRow(widget)
      else:
        form.addRow(label, widget)
      optionWidgets.append(widget)
    boxLayout.addLayout(form, 1)

    buttonLayout = QtWidgets.QVBoxLayout()
    startButton = QtWidgets.QPushButton(startText)
    startButton.setMinimumWidth(90)
    startButton.clicked.connect(lambda: self.toggleComponent(name))
    status = QtWidgets.QLabel()
    status.setAlignment(QtCore.Qt.AlignCenter)
    buttonLayout.addWidget(startButton)
    buttonLayout.addWidget(status)
    buttonLayout.addStretch(1)
    boxLayout.addLayout(buttonLayout)
    layout.addWidget(box)

    log = QtWidgets.QPlainTextEdit()
    log.setReadOnly(True)
    log.setMaximumBlockCount(LOG_LINES)
    log.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))
    self.logTabs.addTab(log, title)
    self.logs[name] = log
    component.output.connect(lambda text: self.appendLog(log, text))
    component.changed.connect(self.updateOptions)
    self.componentWidgets[name] = (box, startButton, status, optionWidgets)
    self.checkableKeys[name] = checkableKey

  def appendLog(self, log, text):
    scrollBar = log.verticalScrollBar()
    atEnd = scrollBar.value() >= scrollBar.maximum() - 4
    cursor = log.textCursor()
    cursor.movePosition(QtGui.QTextCursor.End)
    cursor.insertText(text)
    if atEnd:
      scrollBar.setValue(scrollBar.maximum())

  def updateOptions(self):
    anyRunning = False
    for name, component in self.components.items():
      box, startButton, status, optionWidgets = self.componentWidgets[name]
      checkableKey = self.checkableKeys[name]
      # The group's check box would also disable the Stop button: hide it while running. Without
      # signals, so that showing it again (which checks it) does not overwrite the saved choice.
      if checkableKey and box.isCheckable() == component.running:
        box.blockSignals(True)
        box.setCheckable(not component.running)
        if not component.running:
          box.setChecked(self.settings.value(checkableKey, True, type=bool))
        box.blockSignals(False)
      enabled = not box.isCheckable() or box.isChecked()
      if component.detached:
        startButton.setText(component.startText)  # launch only: closed from its own window
        startButton.setEnabled(not component.running)
      else:
        startButton.setText("Stop" if component.running else component.startText)
        startButton.setEnabled((enabled or component.running) and component.status != "Stopping…")
      status.setText(component.status)
      status.setStyleSheet(f"color: {STATUS_COLORS[component.status]}; font-weight: bold")
      for widget in optionWidgets:
        widget.setEnabled(not component.running)  # options apply at the next start
      anyRunning = anyRunning or component.running
    self.bendingBox.setEnabled(self.mockTypeBox.currentText() == MOCK_REACTIVE and not self.components["mock"].running)
    self.stopAllButton.setEnabled(any(c.running and not c.detached for c in self.components.values()))
    # Workspace and ROS domain apply to every part: keep them while anything runs
    for widget in (self.workspaceBox, self.slicerRos2Box, self.domainIdBox):
      widget.setEnabled(not anyRunning)

  # ------------------------------------------------------------------ Commands

  def commandFor(self, name):
    """Shell command for a part, or raise ValueError with the reason it cannot start."""
    workspace = os.path.expanduser(self.workspaceBox.text().strip())
    setup = os.path.join(workspace, SETUP_FILE)
    q = shlex.quote
    if name == "build":
      return f"exec {q(os.path.join(BRINGUP_DIR, 'build.sh'))} --workspace {q(workspace)}"
    if not os.path.isfile(setup):
      raise ValueError(f"{setup} not found. Build the workspace first (Build, or build.sh).")
    source = f"source {q(setup)}"

    if name == "slicer":
      slicerSetup = os.path.join(os.path.expanduser(self.slicerRos2Box.text().strip()), "local_setup.bash")
      if not os.path.isfile(slicerSetup):
        raise ValueError(f"{slicerSetup} not found. Set the SlicerROS2 install folder in Settings.")
      # SlicerROS2 adds the folders in SLICER_ROS2_MODULE_PATHS to Slicer's modules
      return (f"{source} && source {q(slicerSetup)} && "
              'export SLICER_ROS2_MODULE_PATHS="$SMARTNEEDLE_SLICER_MODULE_PATHS${SLICER_ROS2_MODULE_PATHS:+:$SLICER_ROS2_MODULE_PATHS}" && '
              "exec ros2 run slicer_ros2_module slicer")
    if name == "robot":
      return (f"{source} && exec ros2 launch smart_template_cpp robot.launch.py "
              f"needle_type:={q(self.needleTypeBox.currentText())} zframe_config:={q(self.zframeConfigBox.currentText())} "
              f"use_mock_hardware:={str(self.mockHardwareBox.isChecked()).lower()} "
              f"gui:={str(self.robotGuiBox.isChecked()).lower()}")
    if name == "mock":
      tools = os.path.join(workspace, MOCK_TOOLS_DIR)
      port = self.tcpPortBox.value()
      if self.mockTypeBox.currentText() == MOCK_REACTIVE:
        script = os.path.join(tools, "mock_fbg_stream_server_reactive.py")
        arguments = f"--port {port} --curvature-per-m {self.bendingBox.value():g}"
      else:
        script = os.path.join(tools, "mock_fbg_stream_server.py")
        arguments = f"--port {port}"
      if not os.path.isfile(script):
        raise ValueError(f"{script} not found.")
      return f"{source} && exec python3 -u {q(script)} {arguments}"
    if name == "pipeline":
      return (f"{source} && exec ros2 launch fbg_shape_pipeline_cpp fbg_shape_pipeline.launch.py "
              f"tcp_host:={q(self.tcpHostBox.text().strip())} tcp_port:={self.tcpPortBox.value()} "
              f"reconstruction_mode:={q(self.reconstructionBox.currentText())}")
    if name == "trajcontrol":
      return (f"{source} && exec ros2 launch trajcontrol_cpp trajcontrol.launch.py "
              f"insertion_step:={self.insertionStepBox.value():.2f}")  # with a decimal point: a float parameter
    raise ValueError(f"Unknown part {name}")

  def environment(self):
    environment = dict(os.environ)
    domainId = self.domainIdBox.text().strip()
    if domainId:
      environment["ROS_DOMAIN_ID"] = domainId
    environment["PYTHONUNBUFFERED"] = "1"           # output as it happens
    environment["RCUTILS_COLORIZED_OUTPUT"] = "0"
    return environment

  # ------------------------------------------------------------------ Actions

  def startComponent(self, name):
    component = self.components[name]
    if component.running:
      return True
    try:
      command = self.commandFor(name)
    except ValueError as error:
      self.logs[name].appendPlainText(f"[launcher] Cannot start: {error}")
      self.logTabs.setCurrentWidget(self.logs[name])
      QtWidgets.QMessageBox.warning(self, component.name, str(error))
      return False
    component.start(command, self.environment())
    return True

  def toggleComponent(self, name):
    component = self.components[name]
    if component.running:
      if not component.detached:
        component.stop()
    else:
      self.logTabs.setCurrentWidget(self.logs[name])
      self.startComponent(name)

  def startAll(self):
    for name, component in self.components.items():
      box = self.componentWidgets[name][0]
      if component.allowStartAll and (not box.isCheckable() or box.isChecked()):
        if not self.startComponent(name):
          return

  def stopAll(self):
    # Not the detached parts (3D Slicer): they are closed from their own window
    for component in self.components.values():
      if not component.detached:
        component.stop()

  def closeEvent(self, event):
    running = [component.name for component in self.components.values() if component.running and not component.detached]
    if running:
      answer = QtWidgets.QMessageBox.question(
        self, "SmartNeedle Launcher", "Stop these and quit?\n\n" + "\n".join(running))
      if answer != QtWidgets.QMessageBox.Yes:
        event.ignore()
        return
      self.stopAll()
      deadline = time.monotonic() + sum(wait for _, wait in STOP_SIGNALS) + 1.0
      while any(c.running and not c.detached for c in self.components.values()) and time.monotonic() < deadline:
        QtWidgets.QApplication.processEvents(QtCore.QEventLoop.AllEvents, 100)
        time.sleep(0.05)
    self.settings.setValue("window/geometry", self.saveGeometry())
    self.settings.setValue("window/splitter", self.splitter.saveState())
    event.accept()


def main():
  app = QtWidgets.QApplication(sys.argv)
  app.setApplicationName("SmartNeedle Launcher")
  window = LauncherWindow()
  window.show()
  # Ctrl+C in the terminal closes the window (and stops everything) instead of being ignored
  signal.signal(signal.SIGINT, lambda *args: window.close())
  timer = QtCore.QTimer()
  timer.timeout.connect(lambda: None)  # lets Python handle signals while Qt runs
  timer.start(250)
  sys.exit(app.exec_())


if __name__ == "__main__":
  main()
