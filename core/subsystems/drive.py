from typing import Callable, Optional
from wpimath import units
from wpimath.controller import PIDController, ProfiledPIDController
from wpimath.trajectory import TrapezoidProfile
from wpimath.filter import SlewRateLimiter
from wpimath.geometry import Rotation2d, Pose2d, Pose3d, Translation2d
from wpimath.kinematics import ChassisSpeeds, SwerveModulePosition, SwerveModuleState, SwerveDrive4Kinematics
from commands2 import Subsystem, Command, cmd
from pathplannerlib.util import DriveFeedforwards
from lib import logger, telemetry, utils
from lib.classes import State, Position, Alignment, IdleMode, SpeedMode, DriveOrientation, SwerveDriveModuleLocation
from lib.modules.swerve_drive import SwerveDriveModule
import core.constants as constants

class Drive(Subsystem):
  def __init__(
      self, 
      getGyroHeading: Callable[[], units.degrees]
    ) -> None:
    super().__init__()
    self._constants = constants.Subsystems.Drive
    self._getGyroHeading = getGyroHeading

    self._telemetryName = "Robot/Subsystems/Drive"
    
    self._modules = (
      SwerveDriveModule(self._constants.SWERVE_DRIVE_MODULE_CONFIGS[SwerveDriveModuleLocation.FRONT_LEFT]),
      SwerveDriveModule(self._constants.SWERVE_DRIVE_MODULE_CONFIGS[SwerveDriveModuleLocation.FRONT_RIGHT]),
      SwerveDriveModule(self._constants.SWERVE_DRIVE_MODULE_CONFIGS[SwerveDriveModuleLocation.REAR_LEFT]),
      SwerveDriveModule(self._constants.SWERVE_DRIVE_MODULE_CONFIGS[SwerveDriveModuleLocation.REAR_RIGHT])
    )
    self._modulesLockPosition = Position.UNLOCKED

    self._driftCorrectionState = State.STOPPED
    self._driftCorrectionController = PIDController(*self._constants.DRIFT_CORRECTION_CONSTANTS.rotationControlPID)
    self._driftCorrectionController.setTolerance(self._constants.DRIFT_CORRECTION_CONSTANTS.rotationPositionTolerance)
    self._driftCorrectionController.enableContinuousInput(-180.0, 180.0)

    self._targetHeadingLockState = State.STOPPED
    self._targetHeadingLockController = PIDController(*self._constants.TARGET_HEADING_LOCK_CONSTANTS.rotationControlPID)
    self._targetHeadingLockController.setTolerance(self._constants.TARGET_HEADING_LOCK_CONSTANTS.rotationPositionTolerance)
    self._targetHeadingLockController.enableContinuousInput(-180.0, 180.0)
    self._targetHeadingLockRotationInput: units.percent = 0

    self._targetPose: Optional[Pose2d] = None
    self._targetPoseAlignmentState = State.STOPPED

    self._targetPoseAlignmentTranslationXController = ProfiledPIDController(
      *self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationControlPID,
      TrapezoidProfile.Constraints(self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationMaxVelocity, self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationMaxAcceleration)
    )
    self._targetPoseAlignmentTranslationXController.setTolerance(self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationPositionTolerance)
    self._targetPoseAlignmentTranslationYController = ProfiledPIDController(
      *self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationControlPID,
      TrapezoidProfile.Constraints(self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationMaxVelocity, self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationMaxAcceleration)
    )
    self._targetPoseAlignmentTranslationYController.setTolerance(self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationPositionTolerance)
    self._targetPoseAlignmentRotationController = ProfiledPIDController(
      *self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.rotationControlPID, 
      TrapezoidProfile.Constraints(self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.rotationMaxVelocity, self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.rotationMaxAcceleration)
    )
    self._targetPoseAlignmentRotationController.setTolerance(self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.rotationPositionTolerance)
    self._targetPoseAlignmentRotationController.enableContinuousInput(-180.0, 180.0)

    self._translationXInputLimiter = SlewRateLimiter(self._constants.INPUT_RATE_LIMIT_DEMO)
    self._translationYInputLimiter = SlewRateLimiter(self._constants.INPUT_RATE_LIMIT_DEMO)
    self._rotationInputLimiter = SlewRateLimiter(self._constants.INPUT_RATE_LIMIT_DEMO)

    telemetry.log(f'{self._telemetryName}/Bumper/Length', self._constants.BUMPER_LENGTH)
    telemetry.log(f'{self._telemetryName}/Bumper/Width', self._constants.BUMPER_WIDTH)

  def periodic(self) -> None:
    self._updateTelemetry()

  def drive(self, getTranslationXInput: Callable[[], units.percent], getTranslationYInput: Callable[[], units.percent], getRotationInput: Callable[[], units.percent]) -> Command:
    return self.run(
      lambda: self._runDrive(getTranslationXInput(), getTranslationYInput(), getRotationInput())
    ).onlyIf(
      lambda: self._modulesLockPosition == Position.UNLOCKED
    ).withName("Drive:Drive")

  def _runDrive(self, translationXInput: units.percent, translationYInput: units.percent, rotationInput: units.percent) -> None:
    if self._targetHeadingLockState == State.RUNNING:
      rotationInput = self._targetHeadingLockRotationInput
    else:
      if self._constants.DRIFT_CORRECTION == State.ENABLED:
        isTranslating: bool = translationXInput != 0 or translationYInput != 0
        isRotating: bool = rotationInput != 0
        if isTranslating and not isRotating and not self._driftCorrectionState == State.RUNNING:
          self._driftCorrectionState = State.RUNNING
          self._driftCorrectionController.reset()
          self._driftCorrectionController.setSetpoint(self._getGyroHeading())
        elif isRotating or not isTranslating:
          self._driftCorrectionState = State.STOPPED
        if self._driftCorrectionState == State.RUNNING:
          rotationInput = self._driftCorrectionController.calculate(self._getGyroHeading())
          if self._driftCorrectionController.atSetpoint():
            rotationInput = 0
  
    if self._constants.SPEED_MODE == SpeedMode.DEMO:
      translationXInput = self._translationXInputLimiter.calculate(translationXInput * self._constants.INPUT_LIMIT_DEMO) if translationXInput != 0 else 0
      translationYInput = self._translationYInputLimiter.calculate(translationYInput * self._constants.INPUT_LIMIT_DEMO) if translationYInput != 0 else 0
      rotationInput = self._rotationInputLimiter.calculate(rotationInput * self._constants.INPUT_LIMIT_DEMO) if rotationInput != 0 else 0

    translationXVelocity: units.meters_per_second = translationXInput * self._constants.TRANSLATION_MAX_VELOCITY
    translationYVelocity: units.meters_per_second = translationYInput * self._constants.TRANSLATION_MAX_VELOCITY
    rotationVelocity: units.degrees_per_second = rotationInput * self._constants.ROTATION_MAX_VELOCITY
    
    self.setChassisSpeeds(
      ChassisSpeeds.fromFieldRelativeSpeeds(translationXVelocity, translationYVelocity, units.degreesToRadians(rotationVelocity), Rotation2d.fromDegrees(self._getGyroHeading()))
      if self._constants.DRIVE_ORIENTATION == DriveOrientation.FIELD else
      ChassisSpeeds(translationXVelocity, translationYVelocity, units.degreesToRadians(rotationVelocity))
    )

  def setChassisSpeeds(self, chassisSpeeds: ChassisSpeeds, driveFeedforwards: Optional[DriveFeedforwards] = None) -> None:
    self._setModuleStates(chassisSpeeds)

  def getChassisSpeeds(self) -> ChassisSpeeds:
    return self._constants.SWERVE_DRIVE_KINEMATICS.toChassisSpeeds(self._getModuleStates())

  def getModulePositions(self) -> tuple[SwerveModulePosition, SwerveModulePosition, SwerveModulePosition, SwerveModulePosition]:
    return (
      self._modules[SwerveDriveModuleLocation.FRONT_LEFT].getPosition(), 
      self._modules[SwerveDriveModuleLocation.FRONT_RIGHT].getPosition(), 
      self._modules[SwerveDriveModuleLocation.REAR_LEFT].getPosition(), 
      self._modules[SwerveDriveModuleLocation.REAR_RIGHT].getPosition()
    )

  def _setModuleStates(self, chassisSpeeds: ChassisSpeeds) -> None: 
    swerveModuleStates = SwerveDrive4Kinematics.desaturateWheelSpeeds(
      self._constants.SWERVE_DRIVE_KINEMATICS.toSwerveModuleStates(
        ChassisSpeeds.discretize(
          self._constants.SWERVE_DRIVE_KINEMATICS.toChassisSpeeds(
            SwerveDrive4Kinematics.desaturateWheelSpeeds(
              self._constants.SWERVE_DRIVE_KINEMATICS.toSwerveModuleStates(chassisSpeeds), 
              self._constants.TRANSLATION_MAX_VELOCITY
            )), 0.02
        )
      ), self._constants.TRANSLATION_MAX_VELOCITY
    )
    for index, module in enumerate(self._modules):
      module.setTargetState(swerveModuleStates[index])

    if self._targetPoseAlignmentState != State.RUNNING:
      if chassisSpeeds.vx != 0 or chassisSpeeds.vy != 0 or chassisSpeeds.omega != 0:
        self._targetPoseAlignmentState = State.STOPPED

  def _getModuleStates(self) -> tuple[SwerveModuleState, SwerveModuleState, SwerveModuleState, SwerveModuleState]:
    return (
      self._modules[SwerveDriveModuleLocation.FRONT_LEFT].getState(), 
      self._modules[SwerveDriveModuleLocation.FRONT_RIGHT].getState(), 
      self._modules[SwerveDriveModuleLocation.REAR_LEFT].getState(), 
      self._modules[SwerveDriveModuleLocation.REAR_RIGHT].getState()
    )

  def _setIdleMode(self, idleMode: IdleMode) -> None:
    for module in self._modules: module.setIdleMode(idleMode)
    telemetry.log(f'{self._telemetryName}/IdleMode', idleMode.name)

  def holdCoastMode(self) -> Command:
    return self.startEnd(
      lambda: self._setIdleMode(IdleMode.COAST),
      lambda: self._setIdleMode(IdleMode.BRAKE)
    ).withName("Drive:HoldCoastMode")

  def lockSwerveModules(self) -> Command:
    return self.startEnd(
      lambda: self._setSwerveModulesLockPosition(Position.LOCKED),
      lambda: self._setSwerveModulesLockPosition(Position.UNLOCKED)
    ).withName("Drive:LockSwerveModules")
  
  def _setSwerveModulesLockPosition(self, position: Position) -> None:
    self._modulesLockPosition = position
    if position == Position.LOCKED:
      for index, module in enumerate(self._modules): 
        module.setTargetState(SwerveModuleState(0, Rotation2d.fromDegrees(45 if index in { 0, 3 } else -45)))

  def alignToTargetPose(self, getRobotPose: Callable[[], Pose2d], getTargetPose: Callable[[], Pose3d], alignment = Alignment.POSE) -> Command:
    return self.startRun(
      lambda: self._initTargetPoseAlignment(getRobotPose(), getTargetPose(), alignment),
      lambda: self._runTargetPoseAlignment(getRobotPose())
    ).until(
      lambda: self._targetPoseAlignmentState == State.COMPLETED
    ).finallyDo(
      lambda end: self._endTargetPoseAlignment()
    )
  
  def _initTargetPoseAlignment(self, robotPose: Pose2d, targetPose: Pose3d, alignment: Alignment) -> None:
    match alignment:
      case Alignment.POSE:
        self._targetPose = targetPose.toPose2d()
      case Alignment.ROTATION:
        self._targetPose = Pose2d(robotPose.translation(), targetPose.toPose2d().rotation()) 
      case Alignment.HEADING:
        self._targetPose = Pose2d(robotPose.translation(), Rotation2d.fromDegrees(utils.wrapAngle(utils.getTargetHeading(robotPose, targetPose)))) 
      case _:
        self._targetPose = robotPose
    self._targetPoseAlignmentTranslationXController.reset(0)
    self._targetPoseAlignmentTranslationXController.setGoal(0)
    self._targetPoseAlignmentTranslationYController.reset(0)
    self._targetPoseAlignmentTranslationYController.setGoal(0)
    self._targetPoseAlignmentRotationController.reset(robotPose.rotation().degrees())
    self._targetPoseAlignmentRotationController.setGoal(self._targetPose.rotation().degrees())
    self._targetPoseAlignmentState = State.RUNNING

  def _runTargetPoseAlignment(self, robotPose: Pose2d) -> None:
    if self._targetPose is not None:
      if (
        not self._targetPoseAlignmentTranslationXController.atGoal() or
        not self._targetPoseAlignmentTranslationYController.atGoal() or
        not self._targetPoseAlignmentRotationController.atGoal()
      ):
        t = self._targetPose - robotPose
        vx = utils.clampValue(self._targetPoseAlignmentTranslationXController.calculate(t.X()), -self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationMaxVelocity, self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationMaxVelocity)
        vy = utils.clampValue(self._targetPoseAlignmentTranslationYController.calculate(t.Y()), -self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationMaxVelocity, self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.translationMaxVelocity)
        vo = utils.clampValue(self._targetPoseAlignmentRotationController.calculate(robotPose.rotation().degrees()), -self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.rotationMaxVelocity, self._constants.TARGET_POSE_ALIGNMENT_CONSTANTS.rotationMaxVelocity)
        self._setModuleStates(ChassisSpeeds(-vx, -vy, units.degreesToRadians(vo)))
      else:
        self._targetPoseAlignmentState = State.COMPLETED

  def _endTargetPoseAlignment(self) -> None:
    self._setModuleStates(ChassisSpeeds())
    if self._targetPoseAlignmentState != State.COMPLETED:
      self._targetPoseAlignmentState = State.STOPPED

  def isAlignedToTargetPose(self) -> bool:
    return self._targetPoseAlignmentState == State.COMPLETED

  def lockToTargetHeading(self, getRobotPose: Callable[[], Pose2d], getTargetPose: Callable[[], Pose3d]) -> Command:
    return cmd.startRun(
      lambda: self._initTargetHeadingLock(getTargetPose()),
      lambda: self._runTargetHeadingLock(getRobotPose())
    ).finallyDo(
      lambda end: self._endTargetHeadingLock()
    )

  def _initTargetHeadingLock(self, targetPose: Pose3d) -> None:
    self._targetPose = targetPose.toPose2d()
    self._targetHeadingLockController.reset()
    self._targetHeadingLockState = State.RUNNING

  def _runTargetHeadingLock(self, robotPose: Pose2d) -> None:
    if self._targetPose is not None:
      self._targetHeadingLockController.setSetpoint(utils.wrapAngle(utils.getTargetHeading(robotPose, self._targetPose)))
      self._targetHeadingLockRotationInput = self._targetHeadingLockController.calculate(robotPose.rotation().degrees()) if not self._targetHeadingLockController.atSetpoint() else 0

  def _endTargetHeadingLock(self) -> None:
    self._targetHeadingLockState = State.STOPPED
    self._targetHeadingLockRotationInput = 0

  def isLockedToTargetHeading(self) -> bool:
    return self._targetHeadingLockState == State.RUNNING and self._targetHeadingLockController.atSetpoint()
  
  def reset(self) -> None:
    self.setChassisSpeeds(ChassisSpeeds())
    self._driftCorrectionState = State.STOPPED
    self._targetPoseAlignmentState = State.STOPPED
    self._targetHeadingLockState = State.STOPPED
    self._targetPose = None

  def _updateTelemetry(self) -> None:
    telemetry.log(f'{self._telemetryName}/Modules/States', list(self._getModuleStates()), element_type = SwerveModuleState)
    telemetry.log(f'{self._telemetryName}/TargetPoseAlignmentState', self._targetPoseAlignmentState.name)
    telemetry.log(f'{self._telemetryName}/IsAlignedToTargetPose', self.isAlignedToTargetPose())
    telemetry.log(f'{self._telemetryName}/TargetHeadingLockState', self._targetHeadingLockState.name)
    telemetry.log(f'{self._telemetryName}/IsLockedToTargetHeading', self.isLockedToTargetHeading())
    telemetry.log(f'{self._telemetryName}/Modules/LockPosition', self._modulesLockPosition.name)
