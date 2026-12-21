within MetroscopeModelingLibrary.SensorsControl.MoistAir;
model FlowSensor
  package MoistAirMedium = MetroscopeModelingLibrary.Utilities.Media.MoistAirMedium;

  extends Partial.SensorsControl.FlowSensor(
    redeclare MetroscopeModelingLibrary.MoistAir.Connectors.Inlet C_in,
    redeclare MetroscopeModelingLibrary.MoistAir.Connectors.Outlet C_out,
    redeclare MetroscopeModelingLibrary.MoistAir.BaseClasses.IsoPHFlowModel flow_model,
    redeclare MetroscopeModelingLibrary.MoistAir.BaseClasses.IsoPHFlowModel normo_flow_model,
    redeclare MetroscopeModelingLibrary.MoistAir.BoundaryConditions.Source Normo_Source,
    redeclare MetroscopeModelingLibrary.MoistAir.BoundaryConditions.Sink fluidSink,
    redeclare MetroscopeModelingLibrary.Sensors.MoistAir.PressureSensor Normo_pressurSensor,
    redeclare MetroscopeModelingLibrary.Sensors.MoistAir.TemperatureSensor Normo_temperatureSensor,
    redeclare package Medium = MoistAirMedium,
    h_0=1e3) annotation (IconMap(primitivesVisible=true));

  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.MoistAirSensorIcon;
  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.FlowIcon;

end FlowSensor;
