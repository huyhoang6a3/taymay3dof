class RobotAppError(Exception):
    pass


class ConfigurationError(RobotAppError):
    pass


class ValidationError(RobotAppError):
    pass


class KinematicsError(RobotAppError):
    pass


class UnreachableTargetError(KinematicsError):
    pass


class SingularityError(KinematicsError):
    pass


class JointLimitError(RobotAppError):
    pass


class MotionError(RobotAppError):
    pass


class SafetyViolationError(RobotAppError):
    pass


class EmergencyStopActiveError(SafetyViolationError):
    pass


class HardwareError(RobotAppError):
    pass


class CommunicationError(HardwareError):
    pass


class CommandTimeoutError(CommunicationError):
    pass
