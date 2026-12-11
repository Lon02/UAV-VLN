"""Minimal RGB window using the installed rqt_image_view C++ renderer.

Python configures Qt and launches the plugin; it never receives or copies image
messages. This entry does not start a camera, recording, model or flight node.
"""
from pathlib import Path
import argparse
import sys

import yaml
from rqt_gui.main import Main


CONFIG=Path(__file__).with_name('config')/'preview.yaml'


class RGBPreview(Main):
    def __init__(self,settings):
        super().__init__(settings_filename='uav_rgb_preview')
        self.preview=settings
        self.window=None
        self.applied=None

    def create_application(self,argv):
        app=super().create_application(argv)
        from python_qt_binding.QtCore import QTimer
        # The C++ plugin is loaded before the Qt event loop starts.
        QTimer.singleShot(0,lambda:self.configure(app))
        return app

    def configure(self,app):
        from python_qt_binding.QtCore import QObject,QEvent,Signal,Qt
        from python_qt_binding.QtWidgets import QAction,QAbstractButton,QAbstractScrollArea,QBoxLayout,QCheckBox,QComboBox,QDockWidget,QFrame,QMainWindow,QWidget,QToolBar
        windows=[w for w in app.topLevelWidgets() if isinstance(w,QMainWindow)]
        if len(windows)!=1:
            raise RuntimeError('Expected one standalone RGB main window')
        window=windows[0]
        smooth=window.findChild(QCheckBox,'smooth_image_check_box')
        toolbar=window.findChild(QWidget,'toolbar_widget')
        original=window.findChild(QAbstractButton,'zoom_1_push_button')
        frame=window.findChild(QFrame,'image_frame')
        topics=window.findChild(QComboBox,'topics_combo_box')
        if smooth is None or toolbar is None or original is None or frame is None or topics is None:
            raise RuntimeError('Installed image viewer UI does not match its supported controls')
        # rqt stores transport as "BASE compressed" in combo itemData. An
        # undiscovered /compressed argument otherwise becomes a raw Image
        # subscription to the compressed topic. Set the transport explicitly,
        # using the plugin's existing topic-change slot, before any publisher.
        topic=self.preview['topic']
        selection=topic.rsplit('/',1)[0]+' compressed' if topic.endswith('/compressed') else topic
        index=topics.findText(topic)
        if index<0:
            topics.addItem(topic,selection);index=topics.count()-1
        topics.setItemData(index,selection)
        topics.setCurrentIndex(-1);topics.setCurrentIndex(index)
        smooth.setChecked(bool(self.preview['smooth_scaling']))
        # Original zoom includes 2*lineWidth. No internal border means the
        # image area and frame have exactly the source pixel dimensions.
        frame.setFrameStyle(QFrame.NoFrame);frame.setLineWidth(0)
        native=bool(self.preview['native_size'])
        # The Original-zoom button starts disabled until the first image;
        # setChecked still emits its toggled signal before that image arrives.
        original.setChecked(native)
        for action in window.findChildren(QAction):
            if action.text().replace('&','')=='Hide toolbar' and action.isCheckable() and not action.isChecked():
                action.trigger()
        toolbar.hide()
        for dock in window.findChildren(QDockWidget):
            # rqt's title bar owns save_settings(); keep that object alive so
            # normal close/perspective persistence still works.
            title_bar=dock.titleBarWidget()
            if title_bar is not None:
                for child in title_bar.findChildren(QWidget):child.hide()
                if title_bar.layout() is not None:
                    title_bar.layout().setContentsMargins(0,0,0,0)
                title_bar.hide();title_bar.setFixedHeight(0)
        for bar in window.findChildren(QToolBar):bar.hide()
        window.menuBar().hide();window.statusBar().hide()
        at=frame.parentWidget();viewport=frame
        while at is not None:
            if isinstance(at.layout(),QBoxLayout):
                at.layout().setContentsMargins(0,0,0,0);at.layout().setSpacing(0)
            if isinstance(at,QAbstractScrollArea):viewport=at.viewport()
            at=at.parentWidget()
        window.setWindowTitle(self.preview['title'])
        window.resize(int(self.preview['width']),int(self.preview['height']))
        if 'x' in self.preview and 'y' in self.preview:
            window.move(int(self.preview['x']),int(self.preview['y']))
        if native:
            class NativeSizer(QObject):
                fit_requested=Signal()
                def __init__(self):
                    super().__init__(window)
                    self.fit_requested.connect(self.fit,Qt.QueuedConnection)
                    frame.installEventFilter(self)
                    viewport.installEventFilter(self)
                def eventFilter(self,obj,event):
                    if event.type()==QEvent.Resize:self.fit_requested.emit()
                    return False
                def fit(self):
                    # The C++ renderer fixes its frame after receiving an
                    # image, including when replay changes resolution. Never
                    # resize a window from the ROS image callback thread.
                    if frame.minimumSize()==frame.maximumSize():
                        target=window.size()+frame.size()-viewport.size()
                        if window.minimumSize()!=target or window.maximumSize()!=target:
                            window.setFixedSize(target)
            self.native_sizer=NativeSizer()
            self.native_sizer.fit_requested.emit()
        self.window=window
        overlay=self.preview.get('detections',{})
        if overlay.get('enabled',False):
            from overlay import DetectionOverlay
            self.detection_overlay=DetectionOverlay(frame,app,overlay)
        self.applied=dict(native_size=original.isChecked(),smooth_scaling=smooth.isChecked(),toolbar_visible=toolbar.isVisible(),
                          title=window.windowTitle(),width=window.width(),height=window.height())


def run(settings=None,main_type=RGBPreview):
    settings=settings or yaml.safe_load(CONFIG.read_text())
    # This wrapper's YAML, not an old rqt perspective, owns topic/layout.
    # Start the plugin without a topic, then select BASE+transport together in
    # configure(). Otherwise an undiscovered suffix can first register the
    # compressed topic as raw Image, which DDS cannot retype in that process.
    # --clear-config affects only our dedicated uav_rgb_preview settings file.
    argv=['rgb_preview','--hide-title','--clear-config']
    if settings['always_on_top']:argv.append('--on-top')
    return main_type(settings).main(argv,standalone='rqt_image_view/ImageView')


def settings_from_args(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic',help='Recorded or live image topic')
    parser.add_argument('--no-detections',action='store_true',
                        help='Image already annotated, or no detection metadata recorded')
    parser.add_argument('--use-sim-time',action='store_true',help='Age detection boxes using rosbag /clock')
    args=parser.parse_args(argv)
    settings=yaml.safe_load(CONFIG.read_text())
    if args.topic:settings['topic']=args.topic
    if args.no_detections:settings['detections']['enabled']=False
    if args.use_sim_time:
        settings['title']='RGB · 回放'
        settings['detections']['use_sim_time']=True
    return settings


if __name__=='__main__':sys.exit(run(settings_from_args()))
