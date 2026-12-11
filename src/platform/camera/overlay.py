"""Small Qt metadata overlay; RGB decoding/rendering stays in the C++ plugin."""
import json
import math

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from python_qt_binding.QtCore import QEvent, QRectF, Qt, QTimer
from python_qt_binding.QtGui import QColor, QFont, QPainter, QPen
from python_qt_binding.QtWidgets import QWidget


def visible_objects(result, now_ns, max_age_s, target_only=False):
    """Display only recent, finite image boxes, without inventing tracking."""
    if not result or not -.05 <= (now_ns-result['stamp_ns'])*1e-9 <= max_age_s:
        return []
    width,height=result['width'],result['height']
    if width<=0 or height<=0:return []
    selected=[]
    for obj in result['objects']:
        if target_only and not obj.get('is_target'):continue
        if obj.get('field_scope',{}).get('status')=='outside':continue
        box=obj['bbox_xyxy']
        if len(box)!=4 or not all(math.isfinite(x) for x in box):continue
        x1,y1,x2,y2=box
        if x2<=x1 or y2<=y1:continue
        selected.append(obj)
    return selected


class DetectionOverlay(QWidget):
    def __init__(self,frame,app,settings):
        super().__init__(frame)
        self.frame=frame;self.settings=settings;self.result=None
        self.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.setGeometry(frame.contentsRect());frame.installEventFilter(self)
        self.context=Context()
        rclpy.init(args=[],context=self.context,signal_handler_options=SignalHandlerOptions.NO)
        self.node=Node('rgb_detection_overlay',context=self.context,
                       parameter_overrides=[Parameter('use_sim_time',value=bool(settings.get('use_sim_time',False)))])
        self.executor=SingleThreadedExecutor(context=self.context);self.executor.add_node(self.node)
        self.node.create_subscription(String,settings['topic'],self.receive,1)
        self.timer=QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(20)
        app.aboutToQuit.connect(self.close_input)
        self.show();self.raise_()

    def receive(self,msg):
        result=json.loads(msg.data)
        # Same image-coordinate fields used by the existing perception display.
        if not {'stamp_ns','width','height','objects'}<=result.keys():return
        self.result=result
        self.update()

    def tick(self):
        self.executor.spin_once(timeout_sec=0.)
        if self.result and not visible_objects(self.result,self.node.get_clock().now().nanoseconds,
                                             self.settings['max_age_s'],self.settings['target_only']):
            # Repaint once on expiry/empty results so old boxes disappear.
            self.result=None;self.update()

    def eventFilter(self,obj,event):
        if obj is self.frame and event.type()==QEvent.Resize:self.setGeometry(self.frame.contentsRect())
        return False

    def paintEvent(self,event):
        now=self.node.get_clock().now().nanoseconds
        objects=visible_objects(self.result,now,self.settings['max_age_s'],self.settings['target_only'])
        if not objects:return
        painter=QPainter(self);painter.setFont(QFont('Sans Serif',10))
        sx,sy=self.width()/self.result['width'],self.height()/self.result['height']
        for obj in objects:
            color=QColor(70,210,255)
            if obj.get('is_target'):
                color=QColor(40,255,110) if obj.get('position_usable') else QColor(255,190,55)
                if not obj.get('target_candidate'):color=QColor(170,170,170)
            x1,y1,x2,y2=obj['bbox_xyxy']
            rect=QRectF(x1*sx,y1*sy,(x2-x1)*sx,(y2-y1)*sy)
            painter.setPen(QPen(color,2));painter.setBrush(Qt.NoBrush);painter.drawRect(rect)
            label=f"{obj.get('label',obj['name'])} {obj['score']:.2f}"
            if obj.get('is_target'):
                if not obj.get('target_candidate'):label+=' · 颜色筛除'
                elif obj.get('position_usable'):label+=' · 已定位'
                else:label+=' · 候选'
            metrics=painter.fontMetrics();w=metrics.horizontalAdvance(label)+10;h=metrics.height()+6
            x=max(0.,min(rect.left(),self.width()-w));y=max(0.,rect.top()-h)
            painter.fillRect(QRectF(x,y,w,h),QColor(20,24,28,220));painter.setPen(color)
            painter.drawText(QRectF(x+5,y,w-10,h),Qt.AlignVCenter,label)
        painter.end()

    def close_input(self):
        self.timer.stop();self.executor.remove_node(self.node);self.executor.shutdown()
        self.node.destroy_node();self.context.shutdown()
