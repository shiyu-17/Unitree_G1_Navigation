;; Auto-generated. Do not edit!


(when (boundp 'ros_map_edit::SignalPoseNav)
  (if (not (find-package "ROS_MAP_EDIT"))
    (make-package "ROS_MAP_EDIT"))
  (shadow 'SignalPoseNav (find-package "ROS_MAP_EDIT")))
(unless (find-package "ROS_MAP_EDIT::SIGNALPOSENAV")
  (make-package "ROS_MAP_EDIT::SIGNALPOSENAV"))
(unless (find-package "ROS_MAP_EDIT::SIGNALPOSENAVREQUEST")
  (make-package "ROS_MAP_EDIT::SIGNALPOSENAVREQUEST"))
(unless (find-package "ROS_MAP_EDIT::SIGNALPOSENAVRESPONSE")
  (make-package "ROS_MAP_EDIT::SIGNALPOSENAVRESPONSE"))

(in-package "ROS")





(defclass ros_map_edit::SignalPoseNavRequest
  :super ros::object
  :slots (_signal ))

(defmethod ros_map_edit::SignalPoseNavRequest
  (:init
   (&key
    ((:signal __signal) 0)
    )
   (send-super :init)
   (setq _signal (round __signal))
   self)
  (:signal
   (&optional __signal)
   (if __signal (setq _signal __signal)) _signal)
  (:serialization-length
   ()
   (+
    ;; uint8 _signal
    1
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; uint8 _signal
       (write-byte _signal s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; uint8 _signal
     (setq _signal (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;;
   self)
  )

(defclass ros_map_edit::SignalPoseNavResponse
  :super ros::object
  :slots (_success _message ))

(defmethod ros_map_edit::SignalPoseNavResponse
  (:init
   (&key
    ((:success __success) nil)
    ((:message __message) "")
    )
   (send-super :init)
   (setq _success __success)
   (setq _message (string __message))
   self)
  (:success
   (&optional (__success :null))
   (if (not (eq __success :null)) (setq _success __success)) _success)
  (:message
   (&optional __message)
   (if __message (setq _message __message)) _message)
  (:serialization-length
   ()
   (+
    ;; bool _success
    1
    ;; string _message
    4 (length _message)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; bool _success
       (if _success (write-byte -1 s) (write-byte 0 s))
     ;; string _message
       (write-long (length _message) s) (princ _message s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; bool _success
     (setq _success (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;; string _message
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setq _message (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
   ;;
   self)
  )

(defclass ros_map_edit::SignalPoseNav
  :super ros::object
  :slots ())

(setf (get ros_map_edit::SignalPoseNav :md5sum-) "3ea9f7faf343e7d231688e00632ffa56")
(setf (get ros_map_edit::SignalPoseNav :datatype-) "ros_map_edit/SignalPoseNav")
(setf (get ros_map_edit::SignalPoseNav :request) ros_map_edit::SignalPoseNavRequest)
(setf (get ros_map_edit::SignalPoseNav :response) ros_map_edit::SignalPoseNavResponse)

(defmethod ros_map_edit::SignalPoseNavRequest
  (:response () (instance ros_map_edit::SignalPoseNavResponse :init)))

(setf (get ros_map_edit::SignalPoseNavRequest :md5sum-) "3ea9f7faf343e7d231688e00632ffa56")
(setf (get ros_map_edit::SignalPoseNavRequest :datatype-) "ros_map_edit/SignalPoseNavRequest")
(setf (get ros_map_edit::SignalPoseNavRequest :definition-)
      "uint8 signal
---
bool success
string message

")

(setf (get ros_map_edit::SignalPoseNavResponse :md5sum-) "3ea9f7faf343e7d231688e00632ffa56")
(setf (get ros_map_edit::SignalPoseNavResponse :datatype-) "ros_map_edit/SignalPoseNavResponse")
(setf (get ros_map_edit::SignalPoseNavResponse :definition-)
      "uint8 signal
---
bool success
string message

")



(provide :ros_map_edit/SignalPoseNav "3ea9f7faf343e7d231688e00632ffa56")


