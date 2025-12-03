; Auto-generated. Do not edit!


(cl:in-package monitor_msgs-msg)


;//! \htmlinclude fault_vec.msg.html

(cl:defclass <fault_vec> (roslisp-msg-protocol:ros-message)
  ((info_vec
    :reader info_vec
    :initarg :info_vec
    :type (cl:vector monitor_msgs-msg:fault_info)
   :initform (cl:make-array 0 :element-type 'monitor_msgs-msg:fault_info :initial-element (cl:make-instance 'monitor_msgs-msg:fault_info)))
   (module_fault_level
    :reader module_fault_level
    :initarg :module_fault_level
    :type cl:integer
    :initform 0))
)

(cl:defclass fault_vec (<fault_vec>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <fault_vec>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'fault_vec)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name monitor_msgs-msg:<fault_vec> is deprecated: use monitor_msgs-msg:fault_vec instead.")))

(cl:ensure-generic-function 'info_vec-val :lambda-list '(m))
(cl:defmethod info_vec-val ((m <fault_vec>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader monitor_msgs-msg:info_vec-val is deprecated.  Use monitor_msgs-msg:info_vec instead.")
  (info_vec m))

(cl:ensure-generic-function 'module_fault_level-val :lambda-list '(m))
(cl:defmethod module_fault_level-val ((m <fault_vec>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader monitor_msgs-msg:module_fault_level-val is deprecated.  Use monitor_msgs-msg:module_fault_level instead.")
  (module_fault_level m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <fault_vec>) ostream)
  "Serializes a message object of type '<fault_vec>"
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'info_vec))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (roslisp-msg-protocol:serialize ele ostream))
   (cl:slot-value msg 'info_vec))
  (cl:let* ((signed (cl:slot-value msg 'module_fault_level)) (unsigned (cl:if (cl:< signed 0) (cl:+ signed 4294967296) signed)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) unsigned) ostream)
    )
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <fault_vec>) istream)
  "Deserializes a message object of type '<fault_vec>"
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'info_vec) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'info_vec)))
    (cl:dotimes (i __ros_arr_len)
    (cl:setf (cl:aref vals i) (cl:make-instance 'monitor_msgs-msg:fault_info))
  (roslisp-msg-protocol:deserialize (cl:aref vals i) istream))))
    (cl:let ((unsigned 0))
      (cl:setf (cl:ldb (cl:byte 8 0) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) unsigned) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'module_fault_level) (cl:if (cl:< unsigned 2147483648) unsigned (cl:- unsigned 4294967296))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<fault_vec>)))
  "Returns string type for a message object of type '<fault_vec>"
  "monitor_msgs/fault_vec")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'fault_vec)))
  "Returns string type for a message object of type 'fault_vec"
  "monitor_msgs/fault_vec")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<fault_vec>)))
  "Returns md5sum for a message object of type '<fault_vec>"
  "3a902bc29c84dd13ce2fe6eb10733ead")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'fault_vec)))
  "Returns md5sum for a message object of type 'fault_vec"
  "3a902bc29c84dd13ce2fe6eb10733ead")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<fault_vec>)))
  "Returns full string definition for message of type '<fault_vec>"
  (cl:format cl:nil "monitor_msgs/fault_info[]  info_vec~%int32   module_fault_level~%================================================================================~%MSG: monitor_msgs/fault_info~%float64 timestamp_sec   ##故障发生时间~%string  module_name		##故障模块或节点名称~%int32   sequence_num	##消息数~%int32   version			##版本号~%int32   error_code		##故障码~%int32   fault_level		##故障等级~%string  msg				##故障描述~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'fault_vec)))
  "Returns full string definition for message of type 'fault_vec"
  (cl:format cl:nil "monitor_msgs/fault_info[]  info_vec~%int32   module_fault_level~%================================================================================~%MSG: monitor_msgs/fault_info~%float64 timestamp_sec   ##故障发生时间~%string  module_name		##故障模块或节点名称~%int32   sequence_num	##消息数~%int32   version			##版本号~%int32   error_code		##故障码~%int32   fault_level		##故障等级~%string  msg				##故障描述~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <fault_vec>))
  (cl:+ 0
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'info_vec) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ (roslisp-msg-protocol:serialization-length ele))))
     4
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <fault_vec>))
  "Converts a ROS message object to a list"
  (cl:list 'fault_vec
    (cl:cons ':info_vec (info_vec msg))
    (cl:cons ':module_fault_level (module_fault_level msg))
))
