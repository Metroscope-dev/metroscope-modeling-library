within MetroscopeModelingLibrary.SensorsControl.FlueGases;
model FlowSensor
  package FlueGasesMedium = MetroscopeModelingLibrary.Utilities.Media.FlueGasesMedium;

  extends Partial.SensorsControl.FlowSensor(
    redeclare MetroscopeModelingLibrary.FlueGases.Connectors.Inlet C_in,
    redeclare MetroscopeModelingLibrary.FlueGases.Connectors.Outlet C_out,
    redeclare MetroscopeModelingLibrary.FlueGases.BaseClasses.IsoPHFlowModel flow_model,
    redeclare MetroscopeModelingLibrary.FlueGases.BaseClasses.IsoPHFlowModel normo_flow_model,
    redeclare MetroscopeModelingLibrary.FlueGases.BoundaryConditions.Source Normo_Source,
    redeclare MetroscopeModelingLibrary.FlueGases.BoundaryConditions.Sink fluidSink,
    redeclare MetroscopeModelingLibrary.Sensors.FlueGases.PressureSensor Normo_pressurSensor,
    redeclare MetroscopeModelingLibrary.Sensors.FlueGases.TemperatureSensor Normo_temperatureSensor,
    redeclare package Medium = FlueGasesMedium) annotation (IconMap(primitivesVisible=true));

  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.FlueGasesSensorIcon;
  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.FlowIcon;

end FlowSensor;
