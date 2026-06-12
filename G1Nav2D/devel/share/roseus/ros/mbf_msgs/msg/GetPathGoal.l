;; Auto-generated. Do not edit!


(when (boundp 'mbf_msgs::GetPathGoal)
  (if (not (find-package "MBF_MSGS"))
    (make-package "MBF_MSGS"))
  (shadow 'GetPathGoal (find-package "MBF_MSGS")))
(unless (find-package "MBF_MSGS::GETPATHGOAL")
  (make-package "MBF_MSGS::GETPATHGOAL"))

(in-package "ROS")
;;//! \htmlinclude GetPathGoal.msg.html
(if (not (find-package "GEOMETRY_MSGS"))
  (ros::roseus-add-msgs "geometry_msgs"))


(defclass mbf_msgs::GetPathGoal
  :super ros::object
  :slots (_use_start_pose _start_pose _target_pose _planner _concurrency_slot _tolerance_from_action _dist_tolerance _angle_tolerance ))

(defmethod mbf_msgs::GetPathGoal
  (:init
   (&key
    ((:use_start_pose __use_start_pose) nil)
    ((:start_pose __start_pose) (instance geometry_msgs::PoseStamped :init))
    ((:target_pose __target_pose) (instance geometry_msgs::PoseStamped :init))
    ((:planner __planner) "")
    ((:concurrency_slot __concurrency_slot) 0)
    ((:tolerance_from_action __tolerance_from_action) nil)
    ((:dist_tolerance __dist_tolerance) 0.0)
    ((:angle_tolerance __angle_tolerance) 0.0)
    )
   (send-super :init)
   (setq _use_start_pose __use_start_pose)
   (setq _start_pose __start_pose)
   (setq _target_pose __target_pose)
   (setq _planner (string __planner))
   (setq _concurrency_slot (round __concurrency_slot))
   (setq _tolerance_from_action __tolerance_from_action)
   (setq _dist_tolerance (float __dist_tolerance))
   (setq _angle_tolerance (float __angle_tolerance))
   self)
  (:use_start_pose
   (&optional (__use_start_pose :null))
   (if (not (eq __use_start_pose :null)) (setq _use_start_pose __use_start_pose)) _use_start_pose)
  (:start_pose
   (&rest __start_pose)
   (if (keywordp (car __start_pose))
       (send* _start_pose __start_pose)
     (progn
       (if __start_pose (setq _start_pose (car __start_pose)))
       _start_pose)))
  (:target_pose
   (&rest __target_pose)
   (if (keywordp (car __target_pose))
       (send* _target_pose __target_pose)
     (progn
       (if __target_pose (setq _target_pose (car __target_pose)))
       _target_pose)))
  (:planner
   (&optional __planner)
   (if __planner (setq _planner __planner)) _planner)
  (:concurrency_slot
   (&optional __concurrency_slot)
   (if __concurrency_slot (setq _concurrency_slot __concurrency_slot)) _concurrency_slot)
  (:tolerance_from_action
   (&optional (__tolerance_from_action :null))
   (if (not (eq __tolerance_from_action :null)) (setq _tolerance_from_action __tolerance_from_action)) _tolerance_from_action)
  (:dist_tolerance
   (&optional __dist_tolerance)
   (if __dist_tolerance (setq _dist_tolerance __dist_tolerance)) _dist_tolerance)
  (:angle_tolerance
   (&optional __angle_tolerance)
   (if __angle_tolerance (setq _angle_tolerance __angle_tolerance)) _angle_tolerance)
  (:serialization-length
   ()
   (+
    ;; bool _use_start_pose
    1
    ;; geometry_msgs/PoseStamped _start_pose
    (send _start_pose :serialization-length)
    ;; geometry_msgs/PoseStamped _target_pose
    (send _target_pose :serialization-length)
    ;; string _planner
    4 (length _planner)
    ;; uint8 _concurrency_slot
    1
    ;; bool _tolerance_from_action
    1
    ;; float32 _dist_tolerance
    4
    ;; float32 _angle_tolerance
    4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; bool _use_start_pose
       (if _use_start_pose (write-byte -1 s) (write-byte 0 s))
     ;; geometry_msgs/PoseStamped _start_pose
       (send _start_pose :serialize s)
     ;; geometry_msgs/PoseStamped _target_pose
       (send _target_pose :serialize s)
     ;; string _planner
       (write-long (length _planner) s) (princ _planner s)
     ;; uint8 _concurrency_slot
       (write-byte _concurrency_slot s)
     ;; bool _tolerance_from_action
       (if _tolerance_from_action (write-byte -1 s) (write-byte 0 s))
     ;; float32 _dist_tolerance
       (sys::poke _dist_tolerance (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _angle_tolerance
       (sys::poke _angle_tolerance (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; bool _use_start_pose
     (setq _use_start_pose (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;; geometry_msgs/PoseStamped _start_pose
     (send _start_pose :deserialize buf ptr-) (incf ptr- (send _start_pose :serialization-length))
   ;; geometry_msgs/PoseStamped _target_pose
     (send _target_pose :deserialize buf ptr-) (incf ptr- (send _target_pose :serialization-length))
   ;; string _planner
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setq _planner (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
   ;; uint8 _concurrency_slot
     (setq _concurrency_slot (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;; bool _tolerance_from_action
     (setq _tolerance_from_action (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;; float32 _dist_tolerance
     (setq _dist_tolerance (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _angle_tolerance
     (setq _angle_tolerance (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;;
   self)
  )

(setf (get mbf_msgs::GetPathGoal :md5sum-) "ea8023f0ba854403b3bdfad0c53086ff")
(setf (get mbf_msgs::GetPathGoal :datatype-) "mbf_msgs/GetPathGoal")
(setf (get mbf_msgs::GetPathGoal :definition-)
      "# ====== DO NOT MODIFY! AUTOGENERATED FROM AN ACTION DEFINITION ======
# Get a path from start_pose or current position to the target pose

# Use start_pose or current position as the beginning of the path
bool use_start_pose

# The start pose for the path; optional, used if use_start_pose is true
geometry_msgs/PoseStamped start_pose

# The pose to achieve with the path
geometry_msgs/PoseStamped target_pose

# Planner to use; defaults to the first one specified on \"planners\" parameter
string planner

# use different slots for concurrency
uint8 concurrency_slot

# Optional: how many meters/radians away from the goal can end the created path. The final pose of the
# path must be within tolerance range (position and orientation) for MBF to return a success outcome.
bool tolerance_from_action
float32 dist_tolerance
float32 angle_tolerance


================================================================================
MSG: geometry_msgs/PoseStamped
# A Pose with reference coordinate frame and timestamp
Header header
Pose pose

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
MSG: geometry_msgs/Pose
# A representation of pose in free space, composed of position and orientation. 
Point position
Quaternion orientation

================================================================================
MSG: geometry_msgs/Point
# This contains the position of a point in free space
float64 x
float64 y
float64 z

================================================================================
MSG: geometry_msgs/Quaternion
# This represents an orientation in free space in quaternion form.

float64 x
float64 y
float64 z
float64 w

")



(provide :mbf_msgs/GetPathGoal "ea8023f0ba854403b3bdfad0c53086ff")


