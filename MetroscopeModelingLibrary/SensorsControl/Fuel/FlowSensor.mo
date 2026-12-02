within MetroscopeModelingLibrary.SensorsControl.Fuel;
model FlowSensor
  package FuelMedium = MetroscopeModelingLibrary.Utilities.Media.FuelMedium;

  extends Partial.SensorsControl.FlowSensor(
    redeclare MetroscopeModelingLibrary.Fuel.Connectors.Inlet C_in,
    redeclare MetroscopeModelingLibrary.Fuel.Connectors.Outlet C_out,
    redeclare MetroscopeModelingLibrary.Fuel.BaseClasses.IsoPHFlowModel flow_model,
    redeclare MetroscopeModelingLibrary.Fuel.BaseClasses.IsoPHFlowModel normo_flow_model,
    redeclare MetroscopeModelingLibrary.Fuel.BoundaryConditions.Source Normo_Source,
    redeclare MetroscopeModelingLibrary.Fuel.BoundaryConditions.Sink fluidSink,
    redeclare MetroscopeModelingLibrary.Sensors.Fuel.PressureSensor Normo_pressurSensor,
    redeclare MetroscopeModelingLibrary.Sensors.Fuel.TemperatureSensor Normo_temperatureSensor,
    redeclare package Medium = FuelMedium) annotation (IconMap(primitivesVisible=true));

  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.FuelSensorIcon;
  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.FlowIcon;

end FlowSensor;
