within MetroscopeModelingLibrary.SensorsControl.RefMoistAir;
model FlowSensor
  package RefMoistAirMedium = MetroscopeModelingLibrary.Utilities.Media.RefMoistAirMedium;

  extends Partial.SensorsControl.FlowSensor(
    redeclare MetroscopeModelingLibrary.RefMoistAir.Connectors.Inlet C_in,
    redeclare MetroscopeModelingLibrary.RefMoistAir.Connectors.Outlet C_out,
    redeclare MetroscopeModelingLibrary.RefMoistAir.BaseClasses.IsoPHFlowModel flow_model,
    redeclare MetroscopeModelingLibrary.RefMoistAir.BaseClasses.IsoPHFlowModel normo_flow_model,
    redeclare MetroscopeModelingLibrary.RefMoistAir.BoundaryConditions.Source Normo_Source,
    redeclare MetroscopeModelingLibrary.RefMoistAir.BoundaryConditions.Sink fluidSink,
    redeclare MetroscopeModelingLibrary.Sensors.RefMoistAir.PressureSensor Normo_pressurSensor,
    redeclare MetroscopeModelingLibrary.Sensors.RefMoistAir.TemperatureSensor Normo_temperatureSensor,
    redeclare package Medium = RefMoistAirMedium) annotation (IconMap(primitivesVisible=true));

  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.RefMoistAirSensorIcon;
  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.FlowIcon;

end FlowSensor;
