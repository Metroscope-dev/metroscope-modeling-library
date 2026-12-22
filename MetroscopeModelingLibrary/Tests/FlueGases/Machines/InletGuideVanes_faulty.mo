within MetroscopeModelingLibrary.Tests.FlueGases.Machines;
model InletGuideVanes_faulty "MML4 isolated InletGuideVanes faulty test"
  extends MetroscopeModelingLibrary.Utilities.Icons.Tests.FlueGasesTestIcon;
  input MetroscopeModelingLibrary.Utilities.Units.Percentage fault_Qv_decrease(start=10);  // 10 % decrease in volumetric flow

  MetroscopeModelingLibrary.FlueGases.Machines.InletGuideVanes inletGuideVanes(faulty=true)
    annotation (Placement(transformation(extent={{-20,-20},{20,20}}, rotation=0, origin={0,0})));
  MetroscopeModelingLibrary.FlueGases.BoundaryConditions.Source source(
    P_0=100000,
    Q_0=500,
    T_0=293.15,
    h_0=322465)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, rotation=0, origin={-144,0})));
  MetroscopeModelingLibrary.SensorsControl.FlueGases.PressureSensor source_pressure_sensor(
    sensor_function="BC",
    causality="",
    show_causality=true,
    P_start=1,
    signal_unit="barA",
    display_unit="barA",
    P_0=100000,
    Q_0=500,
    h_0=322465)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, rotation=0, origin={-120,0})));
  MetroscopeModelingLibrary.Utilities.Interfaces.BoundaryCondition source_pressure
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, rotation=270,
                                                                             origin={-120,30}), iconTransformation(extent={{-140,220},{-100,260}})));
  MetroscopeModelingLibrary.SensorsControl.FlueGases.TemperatureSensor source_temperature_sensor(
    sensor_function="BC",
    causality="",
    show_causality=true,
    T_start=20,
    signal_unit="degC",
    display_unit="degC",
    P_0=100000,
    Q_0=500,
    h_0=322465,
    T_0=293.15)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, rotation=0, origin={-80,0})));
  MetroscopeModelingLibrary.Utilities.Interfaces.BoundaryCondition source_temperature
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, rotation=270,
                                                                             origin={-80,30}),  iconTransformation(extent={{-140,175},{-100,215}})));
  MetroscopeModelingLibrary.SensorsControl.FlueGases.FlowSensor source_flow_sensor(
    sensor_function="Calibration",
    causality="Qv",
    show_causality=true,
    Q_start=500,
    signal_unit="kg/s",
    display_unit="kg/s",
    P_0=100000,
    Q_0=500,
    h_0=322465)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, rotation=0, origin={-40,0})));
  Utilities.Interfaces.Observable                                  source_flow
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, rotation=270,
                                                                             origin={-40,30}),  iconTransformation(extent={{-140,130},{-100,170}})));
  MetroscopeModelingLibrary.Utilities.Interfaces.GenericReal inletGuideVanes_Opening(
    start=0.8)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, rotation=270,
                                                                             origin={0,33})));
  MetroscopeModelingLibrary.SensorsControl.FlueGases.PressureSensor sink_pressure_sensor(
    sensor_function="Unidentified",
    causality="",
    show_causality=true,
    P_start=1,
    signal_unit="barA",
    display_unit="barA",
    P_0=100000,
    Q_0=500,
    h_0=500000)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, rotation=0, origin={40,0})));
  MetroscopeModelingLibrary.Utilities.Interfaces.Observable sink_pressure
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, rotation=270,
                                                                             origin={40,30}), iconTransformation(extent={{100,220},{140,260}})));
  MetroscopeModelingLibrary.FlueGases.BoundaryConditions.Sink sink
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, rotation=0, origin={66,0})));
  Utilities.Interfaces.RealExpression Qv(y=422.47092) annotation (Placement(transformation(
        extent={{-4,-4},{4,4}},
        rotation=90,
        origin={-40,-26}), iconTransformation(extent={{-200,26},{-180,46}})));
equation
  source.Xi_out = {0.768,0.232,0,0,0};
  inletGuideVanes_Opening = 0.8;
  inletGuideVanes.Qv_decrease = fault_Qv_decrease;

  connect(source_pressure_sensor.P_sensor, source_pressure)
    annotation (Line(points={{-120,10},{-120,30}}, color={0,0,127}));
  connect(source.C_out, source_pressure_sensor.C_in)
    annotation (Line(points={{-139,0},{-130,0}}, color={28,108,200}));
  connect(source_temperature_sensor.T_sensor, source_temperature)
    annotation (Line(points={{-80,10},{-80,30}},   color={0,0,127}));
  connect(source_pressure_sensor.C_out, source_temperature_sensor.C_in)
    annotation (Line(points={{-110,0},{-90,0}},  color={28,108,200}));
  connect(source_flow_sensor.Q_sensor, source_flow)
    annotation (Line(points={{-40,10},{-40,30}},   color={0,0,127}));
  connect(source_temperature_sensor.C_out, source_flow_sensor.C_in)
    annotation (Line(points={{-70,0},{-50,0}},   color={28,108,200}));
  connect(source_flow_sensor.C_out, inletGuideVanes.C_in)
    annotation (Line(points={{-30,0},{-10,0}},  color={28,108,200}));
  connect(inletGuideVanes_Opening, inletGuideVanes.Opening)
    annotation (Line(points={{0,33},{0,16}}, color={0,0,127}));
  connect(sink_pressure_sensor.P_sensor, sink_pressure)
    annotation (Line(points={{40,10},{40,30}}, color={0,0,127}));
  connect(inletGuideVanes.C_out, sink_pressure_sensor.C_in)
    annotation (Line(points={{10,0},{30,0}}, color={28,108,200}));
  connect(sink_pressure_sensor.C_out, sink.C_in)
    annotation (Line(points={{50,0},{61,0}},  color={28,108,200}));
  connect(inletGuideVanes.Qv, Qv.y) annotation (Line(points={{-8.4,-12},{-8.4,-26},{-38,-26}}, color={0,0,127}));
  annotation (experiment(StopTime=1,Tolerance=1e-6), Diagram(coordinateSystem(preserveAspectRatio=false,extent={{-160,-40},{100,80}})),   Documentation(info="<html><p>Approved MML4 sensor/interface structure: AirCompressor and Metroscopia CCGT/NPP. Illustrative initialization point, not plant calibration. Constant supported faults only. No correction or retry after first Dymola attempt.</p><p>Opening has no physical equation in current component; boundary flow remains imposed.</p></html>"),
    Icon(coordinateSystem(extent={{-160,-40},{100,80}})));
end InletGuideVanes_faulty;
