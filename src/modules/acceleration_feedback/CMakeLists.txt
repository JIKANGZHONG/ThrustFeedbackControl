px4_add_module(
	MODULE modules__acceleration_feedback
	MAIN acceleration_feedback
	SRCS
		acceleration_feedback.cpp
		LinearAccelerationFeedback.cpp
		AngularAccelerationFeedback.cpp
		LinearAccelerationEstimator.cpp
		AngularAccelerationEstimator.cpp
		RotorThrustEstimator.cpp
		RotorWrenchCalculator.cpp
	DEPENDS
		px4_work_queue
)
