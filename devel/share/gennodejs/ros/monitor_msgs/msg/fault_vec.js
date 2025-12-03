// Auto-generated. Do not edit!

// (in-package monitor_msgs.msg)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;
let fault_info = require('./fault_info.js');

//-----------------------------------------------------------

class fault_vec {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.info_vec = null;
      this.module_fault_level = null;
    }
    else {
      if (initObj.hasOwnProperty('info_vec')) {
        this.info_vec = initObj.info_vec
      }
      else {
        this.info_vec = [];
      }
      if (initObj.hasOwnProperty('module_fault_level')) {
        this.module_fault_level = initObj.module_fault_level
      }
      else {
        this.module_fault_level = 0;
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type fault_vec
    // Serialize message field [info_vec]
    // Serialize the length for message field [info_vec]
    bufferOffset = _serializer.uint32(obj.info_vec.length, buffer, bufferOffset);
    obj.info_vec.forEach((val) => {
      bufferOffset = fault_info.serialize(val, buffer, bufferOffset);
    });
    // Serialize message field [module_fault_level]
    bufferOffset = _serializer.int32(obj.module_fault_level, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type fault_vec
    let len;
    let data = new fault_vec(null);
    // Deserialize message field [info_vec]
    // Deserialize array length for message field [info_vec]
    len = _deserializer.uint32(buffer, bufferOffset);
    data.info_vec = new Array(len);
    for (let i = 0; i < len; ++i) {
      data.info_vec[i] = fault_info.deserialize(buffer, bufferOffset)
    }
    // Deserialize message field [module_fault_level]
    data.module_fault_level = _deserializer.int32(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    object.info_vec.forEach((val) => {
      length += fault_info.getMessageSize(val);
    });
    return length + 8;
  }

  static datatype() {
    // Returns string type for a message object
    return 'monitor_msgs/fault_vec';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '3a902bc29c84dd13ce2fe6eb10733ead';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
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
    const resolved = new fault_vec(null);
    if (msg.info_vec !== undefined) {
      resolved.info_vec = new Array(msg.info_vec.length);
      for (let i = 0; i < resolved.info_vec.length; ++i) {
        resolved.info_vec[i] = fault_info.Resolve(msg.info_vec[i]);
      }
    }
    else {
      resolved.info_vec = []
    }

    if (msg.module_fault_level !== undefined) {
      resolved.module_fault_level = msg.module_fault_level;
    }
    else {
      resolved.module_fault_level = 0
    }

    return resolved;
    }
};

module.exports = fault_vec;
