; Auto-generated. Do not edit!


(cl:in-package monitor_msgs-msg)


;//! \htmlinclude fault_info.msg.html

(cl:defclass <fault_info> (roslisp-msg-protocol:ros-message)
  ((timestamp_sec
    :reader timestamp_sec
    :initarg :timestamp_sec
    :type cl:float
    :initform 0.0)
   (module_name
    :reader module_name
    :initarg :module_name
    :type cl:string
    :initform "")
   (sequence_num
    :reader sequence_num
    :initarg :sequence_num
    :type cl:integer
    :initform 0)
   (version
    :reader version
    :initarg :version
    :type cl:integer
    :initform 0)
   (error_code
    :reader error_code
    :initarg :error_code
    :type cl:integer
    :initform 0)
   (fault_level
    :reader fault_level
    :initarg :fault_level
    :type cl:integer
    :initform 0)
   (msg
    :reader msg
    :initarg :msg
    :type cl:string
    :initform ""))
)

(cl:defclass fault_info (<fault_info>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <fault_info>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'fault_info)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name monitor_msgs-msg:<fault_info> is deprecated: use monitor_msgs-msg:fault_info instead.")))

(cl:ensure-generic-function 'timestamp_sec-val :lambda-list '(m))
(cl:defmethod timestamp_sec-val ((m <fault_info>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader monitor_msgs-msg:timestamp_sec-val is deprecated.  Use monitor_msgs-msg:timestamp_sec instead.")
  (timestamp_sec m))

(cl:ensure-generic-function 'module_name-val :lambda-list '(m))
(cl:defmethod module_name-val ((m <fault_info>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader monitor_msgs-msg:module_name-val is deprecated.  Use monitor_msgs-msg:module_name instead.")
  (module_name m))

(cl:ensure-generic-function 'sequence_num-val :lambda-list '(m))
(cl:defmethod sequence_num-val ((m <fault_info>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader monitor_msgs-msg:sequence_num-val is deprecated.  Use monitor_msgs-msg:sequence_num instead.")
  (sequence_num m))

(cl:ensure-generic-function 'version-val :lambda-list '(m))
(cl:defmethod version-val ((m <fault_info>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader monitor_msgs-msg:version-val is deprecated.  Use monitor_msgs-msg:version instead.")
  (version m))

(cl:ensure-generic-function 'error_code-val :lambda-list '(m))
(cl:defmethod error_code-val ((m <fault_info>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader monitor_msgs-msg:error_code-val is deprecated.  Use monitor_msgs-msg:error_code instead.")
  (error_code m))

(cl:ensure-generic-function 'fault_level-val :lambda-list '(m))
(cl:defmethod fault_level-val ((m <fault_info>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader monitor_msgs-msg:fault_level-val is deprecated.  Use monitor_msgs-msg:fault_level instead.")
  (fault_level m))

(cl:ensure-generic-function 'msg-val :lambda-list '(m))
(cl:defmethod msg-val ((m <fault_info>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader monitor_msgs-msg:msg-val is deprecated.  Use monitor_msgs-msg:msg instead.")
  (msg m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <fault_info>) ostream)
  "Serializes a message object of type '<fault_info>"
  (cl:let ((bits (roslisp-utils:encode-double-float-bits (cl:slot-value msg 'timestamp_sec))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 32) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 40) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 48) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 56) bits) ostream))
  (cl:let ((__ros_str_len (cl:length (cl:slot-value msg 'module_name))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_str_len) ostream))
  (cl:map cl:nil #'(cl:lambda (c) (cl:write-byte (cl:char-code c) ostream)) (cl:slot-value msg 'module_name))
  (cl:let* ((signed (cl:slot-value msg 'sequence_num)) (unsigned (cl:if (cl:< signed 0) (cl:+ signed 4294967296) signed)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) unsigned) ostream)
    )
  (cl:let* ((signed (cl:slot-value msg 'version)) (unsigned (cl:if (cl:< signed 0) (cl:+ signed 4294967296) signed)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) unsigned) ostream)
    )
  (cl:let* ((signed (cl:slot-value msg 'error_code)) (unsigned (cl:if (cl:< signed 0) (cl:+ signed 4294967296) signed)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) unsigned) ostream)
    )
  (cl:let* ((signed (cl:slot-value msg 'fault_level)) (unsigned (cl:if (cl:< signed 0) (cl:+ signed 4294967296) signed)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) unsigned) ostream)
    )
  (cl:let ((__ros_str_len (cl:length (cl:slot-value msg 'msg))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_str_len) ostream))
  (cl:map cl:nil #'(cl:lambda (c) (cl:write-byte (cl:char-code c) ostream)) (cl:slot-value msg 'msg))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <fault_info>) istream)
  "Deserializes a message object of type '<fault_info>"
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 32) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 40) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 48) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 56) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'timestamp_sec) (roslisp-utils:decode-double-float-bits bits)))
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'module_name) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:slot-value msg 'module_name) __ros_str_idx) (cl:code-char (cl:read-byte istream)))))
    (cl:let ((unsigned 0))
      (cl:setf (cl:ldb (cl:byte 8 0) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) unsigned) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'sequence_num) (cl:if (cl:< unsigned 2147483648) unsigned (cl:- unsigned 4294967296))))
    (cl:let ((unsigned 0))
      (cl:setf (cl:ldb (cl:byte 8 0) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) unsigned) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'version) (cl:if (cl:< unsigned 2147483648) unsigned (cl:- unsigned 4294967296))))
    (cl:let ((unsigned 0))
      (cl:setf (cl:ldb (cl:byte 8 0) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) unsigned) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'error_code) (cl:if (cl:< unsigned 2147483648) unsigned (cl:- unsigned 4294967296))))
    (cl:let ((unsigned 0))
      (cl:setf (cl:ldb (cl:byte 8 0) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) unsigned) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'fault_level) (cl:if (cl:< unsigned 2147483648) unsigned (cl:- unsigned 4294967296))))
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'msg) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:slot-value msg 'msg) __ros_str_idx) (cl:code-char (cl:read-byte istream)))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<fault_info>)))
  "Returns string type for a message object of type '<fault_info>"
  "monitor_msgs/fault_info")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'fault_info)))
  "Returns string type for a message object of type 'fault_info"
  "monitor_msgs/fault_info")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<fault_info>)))
  "Returns md5sum for a message object of type '<fault_info>"
  "be53caad19cf8325000fdb2e7c5cd275")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'fault_info)))
  "Returns md5sum for a message object of type 'fault_info"
  "be53caad19cf8325000fdb2e7c5cd275")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<fault_info>)))
  "Returns full string definition for message of type '<fault_info>"
  (cl:format cl:nil "float64 timestamp_sec   ##故障发生时间~%string  module_name		##故障模块或节点名称~%int32   sequence_num	##消息数~%int32   version			##版本号~%int32   error_code		##故障码~%int32   fault_level		##故障等级~%string  msg				##故障描述~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'fault_info)))
  "Returns full string definition for message of type 'fault_info"
  (cl:format cl:nil "float64 timestamp_sec   ##故障发生时间~%string  module_name		##故障模块或节点名称~%int32   sequence_num	##消息数~%int32   version			##版本号~%int32   error_code		##故障码~%int32   fault_level		##故障等级~%string  msg				##故障描述~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <fault_info>))
  (cl:+ 0
     8
     4 (cl:length (cl:slot-value msg 'module_name))
     4
     4
     4
     4
     4 (cl:length (cl:slot-value msg 'msg))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <fault_info>))
  "Converts a ROS message object to a list"
  (cl:list 'fault_info
    (cl:cons ':timestamp_sec (timestamp_sec msg))
    (cl:cons ':module_name (module_name msg))
    (cl:cons ':sequence_num (sequence_num msg))
    (cl:cons ':version (version msg))
    (cl:cons ':error_code (error_code msg))
    (cl:cons ':fault_level (fault_level msg))
    (cl:cons ':msg (msg msg))
))
