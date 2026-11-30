within MetroscopeModelingLibrary.SensorsControl.SteelworksGases;
model FlowSensor
  package SteelworksGasesMedium = MetroscopeModelingLibrary.Utilities.Media.SteelworksGasesMedium;

  extends Partial.SensorsControl.FlowSensor(
    redeclare MetroscopeModelingLibrary.SteelworksGases.Connectors.Inlet C_in,
    redeclare MetroscopeModelingLibrary.SteelworksGases.Connectors.Outlet C_out,
    redeclare MetroscopeModelingLibrary.SteelworksGases.BaseClasses.IsoPHFlowModel flow_model,
    redeclare MetroscopeModelingLibrary.SteelworksGases.BaseClasses.IsoPHFlowModel normo_flow_model,
    redeclare MetroscopeModelingLibrary.SteelworksGases.BoundaryConditions.Source Normo_Source,
    redeclare MetroscopeModelingLibrary.SteelworksGases.BoundaryConditions.Sink fluidSink,
    redeclare MetroscopeModelingLibrary.Sensors.SteelworksGases.PressureSensor Normo_pressurSensor,
    redeclare MetroscopeModelingLibrary.Sensors.SteelworksGases.TemperatureSensor Normo_temperatureSensor,
    redeclare package Medium = SteelworksGasesMedium) annotation (IconMap(primitivesVisible=true));

  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.SteelworksGasesSensorIcon;
  extends MetroscopeModelingLibrary.Utilities.Icons.Sensors.FlowIcon;

end FlowSensor;
