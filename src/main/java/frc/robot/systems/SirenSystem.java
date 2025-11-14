package frc.robot.systems;

// WPILib Imports

// Third party Hardware Imports
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj.Timer;
// Robot Imports
import frc.robot.TeleopInput;
import frc.robot.motors.SparkMaxWrapper;
import frc.robot.HardwareMap;
import frc.robot.systems.AutoHandlerSystem.AutoFSMState;

enum FSMState {
	START_STATE,
	AUTO_STATE,
	TELEOP_ONE_STATE,
	TELEOP_TWO_STATE,
	TELEOP_THREE_STATE
}

public class SirenSystem extends FSMSystem<FSMState> {
	/* ======================== Constants ======================== */

	private static final float MOTOR_RUN_POWER = 0.1f;

	/* ======================== Private variables ======================== */

	// Hardware devices should be owned by one and only one system. They must
	// be private to their owner system and may not be used elsewhere.
	private SparkMax exampleMotor;

	/* ======================== Constructor ======================== */
	/**
	 * Create FSMSystem and initialize to starting state. Also perform any
	 * one-time initialization or configuration of hardware required. Note
	 * the constructor is called only once when the robot boots.
	 */
	public SirenSystem() {
		// Perform hardware init using a wrapper class
		// this is so we can see motor outputs during simulatiuons
		exampleMotor = new SparkMaxWrapper(HardwareMap.CAN_ID_SPARK_SHOOTER,
			SparkMax.MotorType.kBrushless);

		// Reset state machine
		reset();
	}

	/* ======================== Public methods ======================== */

	// overridden methods don't require javadocs
	// however, you may want to add implementation specific javadocs

	@Override
	public void reset() {
		setCurrentState(FSMState.START_STATE);
		// Call one tick of update to ensure outputs reflect start state
		update(null);
	}

	@Override
	public void update(TeleopInput input) {
		switch (getCurrentState()) {
			case START_STATE:
				handleStartState(input);
				break;

			case AUTO_STATE:
				handleAutoState(input);
				break;
			case TELEOP_ONE_STATE:
				handleTeleopOneState(input);
				break;
			case TELEOP_TWO_STATE:
				handleTeleopTwoState();
				break;
			case TELEOP_THREE_STATE:
				handleTeleopThreeState();
				break;

			default:
				throw new IllegalStateException("Invalid state: " + getCurrentState().toString());
		}
		setCurrentState(nextState(input));
	}

	/* ======================== Protected methods ======================== */

	private double autoStartTime = 0.0;
	private double teleop1StartTime = 0.0;
	private double teleop2StartTime = 0.0;



	@Override
	protected FSMState nextState(TeleopInput input) {
		switch (getCurrentState()) {
			case START_STATE:
				if (input != null) {
					autoStartTime = Timer.getFPGATimestamp();
					return FSMState.AUTO_STATE;
				} else {
					return FSMState.START_STATE;
				}

			case AUTO_STATE:
				if(Timer.getFPGATimestamp()-autoStartTime>2.0)
				{
					teleop1StartTime = Timer.getFPGATimestamp();
					return FSMState.TELEOP_ONE_STATE;
				} else {
					return FSMState.AUTO_STATE;
				}
			
			case TELEOP_ONE_STATE:
				if(Timer.getFPGATimestamp()-teleop1StartTime>5.0)
				{
					teleop2StartTime = Timer.getFPGATimestamp();
					return FSMState.TELEOP_TWO_STATE;
				} else {
					return FSMState.TELEOP_ONE_STATE;
				}

			case TELEOP_TWO_STATE:
				if (Timer.getFPGATimestamp()-teleop2StartTime>8.0)
				{
					return FSMState.TELEOP_THREE_STATE;
				} else {
					return FSMState.TELEOP_TWO_STATE;
				}
			
			//teleop three loops forever
			case TELEOP_THREE_STATE:
				return FSMState.TELEOP_THREE_STATE;

			default:
				throw new IllegalStateException("Invalid state: " + getCurrentState().toString());
		}
	}

	/* ------------------------ FSM state handlers ------------------------ */
	/**
	 * Handle behavior in START_STATE.
	 * @param input Global TeleopInput if robot in teleop mode or null if
	 *        the robot is in autonomous mode.
	 */
	private void handleStartState(TeleopInput input) {
		exampleMotor.set(0);
	}
	/**
	 * Handle behavior in OTHER_STATE.
	 * @param input Global TeleopInput if robot in teleop mode or null if
	 *        the robot is in autonomous mode.
	 */
	private void handleAutoState(TeleopInput input) {
		exampleMotor.set(MOTOR_RUN_POWER);
	}

	/**
	 * Performs action for auto STATE1.
	 * @return if the action carried out has finished executing
	 */
	private boolean handleTeleopOneState(TeleopInput input) {
		if(input!=null)
		{
			double speed = input.getLeftJoystickX();
			exampleMotor.set(speed);
		}
		return true;
	}

	/**
	 * Performs action for auto STATE2.
	 * @return if the action carried out has finished executing
	 */

	private double lastToggleTime = 0;
	private boolean motorOn = false;	 
	private boolean handleTeleopTwoState() {
		double currentTime = Timer.getFPGATimestamp();
		if(currentTime-lastToggleTime>2.0)
		{
			motorOn = !motorOn;
			lastToggleTime = currentTime;
		}
		exampleMotor.set(motorOn ? MOTOR_RUN_POWER:0.0);
		return true;
	}

	/**
	 * Performs action for auto STATE3.
	 * @return if the action carried out has finished executing
	 */

	private double rampSpeed = 0.0;
	private boolean rampUp = true;
	
	private boolean handleTeleopThreeState() {
		if(rampUp)
		{
			rampSpeed+=0.01;
			if(rampSpeed>=1.0)
			{
				rampSpeed=1.0;
				rampUp=false;
			}
		}else{
			rampSpeed-=0.01;
			if(rampSpeed<=0.0)
			{
				rampSpeed=0.0;
				rampUp=true;
			}
		}
		exampleMotor.set(rampSpeed);
		return true;
	}

	@Override
	public boolean updateAutonomous(AutoFSMState autoState) {
		// TODO Auto-generated method stub
		throw new UnsupportedOperationException("Unimplemented method 'updateAutonomous'");
	}
}
