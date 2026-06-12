; Auto-generated. Do not edit!


(cl:in-package ros_map_edit-srv)


;//! \htmlinclude SignalPoseNav-request.msg.html

(cl:defclass <SignalPoseNav-request> (roslisp-msg-protocol:ros-message)
  ((signal
    :reader signal
    :initarg :signal
    :type cl:fixnum
    :initform 0))
)

(cl:defclass SignalPoseNav-request (<SignalPoseNav-request>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <SignalPoseNav-request>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'SignalPoseNav-request)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name ros_map_edit-srv:<SignalPoseNav-request> is deprecated: use ros_map_edit-srv:SignalPoseNav-request instead.")))

(cl:ensure-generic-function 'signal-val :lambda-list '(m))
(cl:defmethod signal-val ((m <SignalPoseNav-request>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader ros_map_edit-srv:signal-val is deprecated.  Use ros_map_edit-srv:signal instead.")
  (signal m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <SignalPoseNav-request>) ostream)
  "Serializes a message object of type '<SignalPoseNav-request>"
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'signal)) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <SignalPoseNav-request>) istream)
  "Deserializes a message object of type '<SignalPoseNav-request>"
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'signal)) (cl:read-byte istream))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<SignalPoseNav-request>)))
  "Returns string type for a service object of type '<SignalPoseNav-request>"
  "ros_map_edit/SignalPoseNavRequest")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'SignalPoseNav-request)))
  "Returns string type for a service object of type 'SignalPoseNav-request"
  "ros_map_edit/SignalPoseNavRequest")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<SignalPoseNav-request>)))
  "Returns md5sum for a message object of type '<SignalPoseNav-request>"
  "3ea9f7faf343e7d231688e00632ffa56")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'SignalPoseNav-request)))
  "Returns md5sum for a message object of type 'SignalPoseNav-request"
  "3ea9f7faf343e7d231688e00632ffa56")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<SignalPoseNav-request>)))
  "Returns full string definition for message of type '<SignalPoseNav-request>"
  (cl:format cl:nil "uint8 signal~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'SignalPoseNav-request)))
  "Returns full string definition for message of type 'SignalPoseNav-request"
  (cl:format cl:nil "uint8 signal~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <SignalPoseNav-request>))
  (cl:+ 0
     1
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <SignalPoseNav-request>))
  "Converts a ROS message object to a list"
  (cl:list 'SignalPoseNav-request
    (cl:cons ':signal (signal msg))
))
;//! \htmlinclude SignalPoseNav-response.msg.html

(cl:defclass <SignalPoseNav-response> (roslisp-msg-protocol:ros-message)
  ((success
    :reader success
    :initarg :success
    :type cl:boolean
    :initform cl:nil)
   (message
    :reader message
    :initarg :message
    :type cl:string
    :initform ""))
)

(cl:defclass SignalPoseNav-response (<SignalPoseNav-response>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <SignalPoseNav-response>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'SignalPoseNav-response)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name ros_map_edit-srv:<SignalPoseNav-response> is deprecated: use ros_map_edit-srv:SignalPoseNav-response instead.")))

(cl:ensure-generic-function 'success-val :lambda-list '(m))
(cl:defmethod success-val ((m <SignalPoseNav-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader ros_map_edit-srv:success-val is deprecated.  Use ros_map_edit-srv:success instead.")
  (success m))

(cl:ensure-generic-function 'message-val :lambda-list '(m))
(cl:defmethod message-val ((m <SignalPoseNav-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader ros_map_edit-srv:message-val is deprecated.  Use ros_map_edit-srv:message instead.")
  (message m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <SignalPoseNav-response>) ostream)
  "Serializes a message object of type '<SignalPoseNav-response>"
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if (cl:slot-value msg 'success) 1 0)) ostream)
  (cl:let ((__ros_str_len (cl:length (cl:slot-value msg 'message))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_str_len) ostream))
  (cl:map cl:nil #'(cl:lambda (c) (cl:write-byte (cl:char-code c) ostream)) (cl:slot-value msg 'message))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <SignalPoseNav-response>) istream)
  "Deserializes a message object of type '<SignalPoseNav-response>"
    (cl:setf (cl:slot-value msg 'success) (cl:not (cl:zerop (cl:read-byte istream))))
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'message) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:slot-value msg 'message) __ros_str_idx) (cl:code-char (cl:read-byte istream)))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<SignalPoseNav-response>)))
  "Returns string type for a service object of type '<SignalPoseNav-response>"
  "ros_map_edit/SignalPoseNavResponse")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'SignalPoseNav-response)))
  "Returns string type for a service object of type 'SignalPoseNav-response"
  "ros_map_edit/SignalPoseNavResponse")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<SignalPoseNav-response>)))
  "Returns md5sum for a message object of type '<SignalPoseNav-response>"
  "3ea9f7faf343e7d231688e00632ffa56")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'SignalPoseNav-response)))
  "Returns md5sum for a message object of type 'SignalPoseNav-response"
  "3ea9f7faf343e7d231688e00632ffa56")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<SignalPoseNav-response>)))
  "Returns full string definition for message of type '<SignalPoseNav-response>"
  (cl:format cl:nil "bool success~%string message~%~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'SignalPoseNav-response)))
  "Returns full string definition for message of type 'SignalPoseNav-response"
  (cl:format cl:nil "bool success~%string message~%~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <SignalPoseNav-response>))
  (cl:+ 0
     1
     4 (cl:length (cl:slot-value msg 'message))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <SignalPoseNav-response>))
  "Converts a ROS message object to a list"
  (cl:list 'SignalPoseNav-response
    (cl:cons ':success (success msg))
    (cl:cons ':message (message msg))
))
(cl:defmethod roslisp-msg-protocol:service-request-type ((msg (cl:eql 'SignalPoseNav)))
  'SignalPoseNav-request)
(cl:defmethod roslisp-msg-protocol:service-response-type ((msg (cl:eql 'SignalPoseNav)))
  'SignalPoseNav-response)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'SignalPoseNav)))
  "Returns string type for a service object of type '<SignalPoseNav>"
  "ros_map_edit/SignalPoseNav")