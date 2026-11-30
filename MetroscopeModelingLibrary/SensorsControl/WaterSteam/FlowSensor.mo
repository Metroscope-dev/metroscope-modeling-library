within MetroscopeModelingLibrary.SensorsControl.WaterSteam;
model FlowSensor
  package WaterSteamMedium = MetroscopeModelingLibrary.Utilities.Media.WaterSteamMedium;

  extends Partial.SensorsControl.FlowSensor(
    redeclare MetroscopeModelingLibrary.WaterSteam.Connectors.Inlet C_in,
    redeclare MetroscopeModelingLibrary.WaterSteam.Connectors.Outlet C_out,
    redeclare MetroscopeModelingLibrary.WaterSteam.BaseClasses.IsoPHFlowModel flow_model,
    redeclare MetroscopeModelingLibrary.WaterSteam.BaseClasses.IsoPHFlowModel normo_flow_model,
    redeclare MetroscopeModelingLibrary.WaterSteam.BoundaryConditions.Source Normo_Source,
    redeclare MetroscopeModelingLibrary.WaterSteam.BoundaryConditions.Sink fluidSink,
    redeclare MetroscopeModelingLibrary.Sensors.WaterSteam.PressureSensor Normo_pressurSensor,
    redeclare MetroscopeModelingLibrary.Sensors.WaterSteam.TemperatureSensor Normo_temperatureSensor,
    redeclare package Medium = WaterSteamMedium) annotation (IconMap(primitivesVisible=true));

  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.WaterSensorIcon;
  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.FlowIcon;
end FlowSensor;
