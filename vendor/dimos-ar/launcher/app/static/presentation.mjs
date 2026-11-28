/** Presentation is derived from service facts and current user selections. */
export function launcherPresentation({ status, manipulation, simulated, can, planner, settingUp }) {
  const phase = status.phase || "idle";
  const locked = ["starting", "running", "stopping"].includes(phase);
  const busy = ["checking", "installing", "starting", "stopping"].includes(phase);
  const canRequired = manipulation && !simulated;
  const canNeedsSetup = canRequired && ["down", "unconfigured", "bus_off", "missing", "error"].includes(can.state);
  const hardwareMissing = manipulation && (!planner.ready || (canRequired && !(can.state === "ready" && can.ready)));
  const dependenciesReady = status.check_ok === true;
  const setupReady = dependenciesReady && (!manipulation || planner.ready);
  return {
    locked, busy, canRequired, canNeedsSetup, hardwareMissing,
    canSetupDisabled: locked || settingUp || phase === "installing" ||
      (!status.dimos_python && !dependenciesReady),
    startDisabled: locked || busy || !dependenciesReady || settingUp || hardwareMissing,
    installDisabled: locked || busy || settingUp,
    dependencyText: !busy && status.check_ok === false ? "incomplete" : "",
    dependencyPhase: !busy && status.check_ok === false ? "needs_setup" : "",
    setupReady,
    stopLabel: phase === "stopping" ? "Force stop" : "Stop",
    stopDanger: locked,
  };
}
