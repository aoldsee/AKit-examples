package first.robot.subsystems.elevator;

/**
 * Simulated elevator. Everything the real elevator does (configs, follower, Motion Magic, gravity
 * feedforward, soft and hardware limits) is inherited unchanged from {@link ElevatorIOTalonFX}. The
 * only addition is handing the simulated devices to {@link ElevatorSim}, which plays the physical
 * elevator behind them.
 */
public class ElevatorIOTalonFXSim extends ElevatorIOTalonFX {
  public ElevatorIOTalonFXSim(ElevatorSim elevatorSim) {
    super();
    elevatorSim.attach(
        leader.getSimState(),
        follower.getSimState(),
        drumEncoder.getSimState(),
        candi.getSimState());
  }
}
