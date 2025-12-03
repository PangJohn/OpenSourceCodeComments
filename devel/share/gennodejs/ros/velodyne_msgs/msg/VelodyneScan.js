// Auto-generated. Do not edit!

// (in-package velodyne_msgs.msg)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;
let VelodynePacket = require('./VelodynePacket.js');
let std_msgs = _finder('std_msgs');
let monitor_msgs = _finder('monitor_msgs');

//-----------------------------------------------------------

class VelodyneScan {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.header = null;
      this.packets = null;
      this.fault_vec = null;
    }
    else {
      if (initObj.hasOwnProperty('header')) {
        this.header = initObj.header
      }
      else {
        this.header = new std_msgs.msg.Header();
      }
      if (initObj.hasOwnProperty('packets')) {
        this.packets = initObj.packets
      }
      else {
        this.packets = [];
      }
      if (initObj.hasOwnProperty('fault_vec')) {
        this.fault_vec = initObj.fault_vec
      }
      else {
        this.fault_vec = new monitor_msgs.msg.fault_vec();
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type VelodyneScan
    // Serialize message field [header]
    bufferOffset = std_msgs.msg.Header.serialize(obj.header, buffer, bufferOffset);
    // Serialize message field [packets]
    // Serialize the length for message field [packets]
    bufferOffset = _serializer.uint32(obj.packets.length, buffer, bufferOffset);
    obj.packets.forEach((val) => {
      bufferOffset = VelodynePacket.serialize(val, buffer, bufferOffset);
    });
    // Serialize message field [fault_vec]
    bufferOffset = monitor_msgs.msg.fault_vec.serialize(obj.fault_vec, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type VelodyneScan
    let len;
    let data = new VelodyneScan(null);
    // Deserialize message field [header]
    data.header = std_msgs.msg.Header.deserialize(buffer, bufferOffset);
    // Deserialize message field [packets]
    // Deserialize array length for message field [packets]
    len = _deserializer.uint32(buffer, bufferOffset);
    data.packets = new Array(len);
    for (let i = 0; i < len; ++i) {
      data.packets[i] = VelodynePacket.deserialize(buffer, bufferOffset)
    }
    // Deserialize message field [fault_vec]
    data.fault_vec = monitor_msgs.msg.fault_vec.deserialize(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += std_msgs.msg.Header.getMessageSize(object.header);
    length += 1214 * object.packets.length;
    length += monitor_msgs.msg.fault_vec.getMessageSize(object.fault_vec);
    return length + 4;
  }

  static datatype() {
    // Returns string type for a message object
    return 'velodyne_msgs/VelodyneScan';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '9f7549a9bafadfd792cd0fbc00cc5db7';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # Velodyne LIDAR scan packets.
    Header           header         # standard ROS message header
    VelodynePacket[] packets        # vector of raw packets
    monitor_msgs/fault_vec      fault_vec     # error information
    ================================================================================
    MSG: std_msgs/Header
    # Standard metadata for higher-level stamped data types.
    # This is generally used to communicate timestamped data 
    # in a particular coordinate frame.
    # 
    # sequence ID: consecutively increasing ID 
    uint32 seq
    #Two-integer timestamp that is expressed as:
    # * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
    # * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
    # time-handling sugar is provided by the client library
    time stamp
    #Frame this data is associated with
    string frame_id
    
    ================================================================================
    MSG: velodyne_msgs/VelodynePacket
    # Raw Velodyne LIDAR packet.
    
    time stamp              # packet timestamp
    uint8[1206] data        # packet contents
    
    
    ================================================================================
    MSG: monitor_msgs/fault_vec
    monitor_msgs/fault_info[]  info_vec
    int32   module_fault_level
    ================================================================================
    MSG: monitor_msgs/fault_info
    float64 timestamp_sec   ##故障发生时间
    string  module_name		##故障模块或节点名称
    int32   sequence_num	##消息数
    int32   version			##版本号
    int32   error_code		##故障码
    int32   fault_level		##故障等级
    string  msg				##故障描述
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new VelodyneScan(null);
    if (msg.header !== undefined) {
      resolved.header = std_msgs.msg.Header.Resolve(msg.header)
    }
    else {
      resolved.header = new std_msgs.msg.Header()
    }

    if (msg.packets !== undefined) {
      resolved.packets = new Array(msg.packets.length);
      for (let i = 0; i < resolved.packets.length; ++i) {
        resolved.packets[i] = VelodynePacket.Resolve(msg.packets[i]);
      }
    }
    else {
      resolved.packets = []
    }

    if (msg.fault_vec !== undefined) {
      resolved.fault_vec = monitor_msgs.msg.fault_vec.Resolve(msg.fault_vec)
    }
    else {
      resolved.fault_vec = new monitor_msgs.msg.fault_vec()
    }

    return resolved;
    }
};

module.exports = VelodyneScan;
