within MetroscopeModelingLibrary.Tests.Multifluid.HeatExchangers;
model RadiantEvaporator_reverse "Isolated reverse test of a radiant evaporator"
  extends MetroscopeModelingLibrary.Utilities.Icons.Tests.MultifluidTestIcon;
  import MetroscopeModelingLibrary.Utilities.Interfaces;

  MultiFluid.HeatExchangers.RadiantEvaporator evaporator(
    hot_side_heating(T_out_0=863.15),
    T_hot_out(start=863.15))
    annotation (Placement(transformation(extent={{-40,-100},{40,100}})));
  MetroscopeModelingLibrary.WaterSteam.BoundaryConditions.Source
                                       cold_source
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={-235,140})));
  SensorsControl.WaterSteam.PressureSensor cold_pressure_sensor(
    sensor_function="BC", P_start=130, P_0=13000000)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={-195,140})));
  Interfaces.BoundaryCondition cold_pressure(start=cold_pressure_sensor.P_start)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={-195,170}),
      iconTransformation(extent={{-140,110},{-100,150}})));
  SensorsControl.WaterSteam.TemperatureSensor cold_temp_sensor(
    sensor_function="BC", T_start=305, T_0=578.15)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={-155,140})));
  Interfaces.BoundaryCondition cold_temp(start=cold_temp_sensor.T_start)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={-155,170}),
      iconTransformation(extent={{-140,65},{-100,105}})));
  SensorsControl.WaterSteam.FlowSensor cold_flow_sensor(
    sensor_function="BC", Q_start=85, Q_0=85)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={-115,140})));
  Interfaces.BoundaryCondition cold_flow(start=cold_flow_sensor.Q_start)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={-115,170}),
      iconTransformation(extent={{-140,20},{-100,60}})));
  MetroscopeModelingLibrary.FlueGases.BoundaryConditions.Source
                                      hot_source
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={-235,0})));
  SensorsControl.FlueGases.PressureSensor hot_pressure_sensor(
    sensor_function="BC", P_start=1.1, P_0=110000)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={-195,0})));
  Interfaces.BoundaryCondition hot_pressure(start=hot_pressure_sensor.P_start)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={-195,30}),
      iconTransformation(extent={{-140,-25},{-100,15}})));
  SensorsControl.FlueGases.TemperatureSensor hot_temp_sensor(
    sensor_function="BC", T_start=650, T_0=923.15)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={-155,0})));
  Interfaces.BoundaryCondition hot_temp(start=hot_temp_sensor.T_start)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={-155,30}),
      iconTransformation(extent={{-140,-70},{-100,-30}})));
  SensorsControl.FlueGases.FlowSensor hot_flow_sensor(
    sensor_function="BC", Q_start=640, Q_0=640)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={-115,0})));
  Interfaces.BoundaryCondition hot_flow(start=hot_flow_sensor.Q_start)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={-115,30}),
      iconTransformation(extent={{-140,-115},{-100,-75}})));
  SensorsControl.WaterSteam.PressureSensor cold_out_pressure_sensor(
    sensor_function="Calibration", causality="evaporator_Kfr_cold",
    P_start=129.5, P_0=12950000)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={110,-140})));
  Interfaces.CalibrationInput cold_out_pressure(start=cold_out_pressure_sensor.P_start)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={110,-110}),
      iconTransformation(extent={{-140,155},{-100,195}})));
  MetroscopeModelingLibrary.WaterSteam.BoundaryConditions.Sink
                                     cold_sink
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={160,-140})));
  SensorsControl.FlueGases.TemperatureSensor hot_out_temp_sensor(
    sensor_function="Calibration", causality="evaporator_Krad",
    T_start=590, T_0=863.15)
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={110,0})));
  Interfaces.CalibrationInput hot_out_temp(start=hot_out_temp_sensor.T_start)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={110,30}),
      iconTransformation(extent={{-140,-160},{-100,-120}})));
  MetroscopeModelingLibrary.FlueGases.BoundaryConditions.Sink
                                    hot_sink
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, origin={160,0})));

  Interfaces.GenericReal evaporator_Kfr_cold(start=5000)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={-78,60})));
  Interfaces.GenericReal evaporator_Krad(unit="W/K4", start=1e-4)
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={-78,-60})));
  Interfaces.Observable steam_quality(unit="1") "Water outlet vapor mass fraction"
    annotation (Placement(transformation(extent={{-4,-4},{4,4}}, origin={70,-85}),
      iconTransformation(extent={{100,-40},{140,0}})));
equation
  hot_source.Xi_out = {0.752,0.135,0.052,0.061,0};
  steam_quality = evaporator.x_steam_out;

  connect(cold_source.C_out, cold_pressure_sensor.C_in)
    annotation (Line(points={{-230,140},{-205,140}}, color={28,108,200}));
  connect(cold_pressure_sensor.C_out, cold_temp_sensor.C_in)
    annotation (Line(points={{-185,140},{-165,140}}, color={28,108,200}));
  connect(cold_temp_sensor.C_out, cold_flow_sensor.C_in)
    annotation (Line(points={{-145,140},{-125,140}}, color={28,108,200}));
  connect(cold_flow_sensor.C_out, evaporator.C_cold_in)
    annotation (Line(points={{-105,140},{0,140},{0,100}}, color={28,108,200}));
  connect(hot_source.C_out, hot_pressure_sensor.C_in)
    annotation (Line(points={{-230,0},{-205,0}}, color={95,95,95}));
  connect(hot_pressure_sensor.C_out, hot_temp_sensor.C_in)
    annotation (Line(points={{-185,0},{-165,0}}, color={95,95,95}));
  connect(hot_temp_sensor.C_out, hot_flow_sensor.C_in)
    annotation (Line(points={{-145,0},{-125,0}}, color={95,95,95}));
  connect(hot_flow_sensor.C_out, evaporator.C_hot_in)
    annotation (Line(points={{-105,0},{-40,0}}, color={95,95,95}));
  connect(evaporator.C_cold_out, cold_out_pressure_sensor.C_in)
    annotation (Line(points={{0,-100},{0,-140},{100,-140}}, color={28,108,200}));
  connect(cold_out_pressure_sensor.C_out, cold_sink.C_in)
    annotation (Line(points={{120,-140},{155,-140}}, color={28,108,200}));
  connect(evaporator.C_hot_out, hot_out_temp_sensor.C_in)
    annotation (Line(points={{40,0},{100,0}}, color={95,95,95}));
  connect(hot_out_temp_sensor.C_out, hot_sink.C_in)
    annotation (Line(points={{120,0},{155,0}}, color={95,95,95}));

  connect(cold_pressure_sensor.P_sensor, cold_pressure)
    annotation (Line(points={{-195,150},{-195,170}}, color={0,0,127}));
  connect(cold_temp_sensor.T_sensor, cold_temp)
    annotation (Line(points={{-155,150},{-155,170}}, color={0,0,127}));
  connect(cold_flow_sensor.Q_sensor, cold_flow)
    annotation (Line(points={{-115,150},{-115,170}}, color={0,0,127}));
  connect(hot_pressure_sensor.P_sensor, hot_pressure)
    annotation (Line(points={{-195,10},{-195,30}}, color={0,0,127}));
  connect(hot_temp_sensor.T_sensor, hot_temp)
    annotation (Line(points={{-155,10},{-155,30}}, color={0,0,127}));
  connect(hot_flow_sensor.Q_sensor, hot_flow)
    annotation (Line(points={{-115,10},{-115,30}}, color={0,0,127}));
  connect(cold_out_pressure_sensor.P_sensor, cold_out_pressure)
    annotation (Line(points={{110,-130},{110,-110}}, color={0,0,127}));
  connect(hot_out_temp_sensor.T_sensor, hot_out_temp)
    annotation (Line(points={{110,10},{110,30}}, color={0,0,127}));
  connect(evaporator_Kfr_cold, evaporator.Kfr_cold)
    annotation (Line(points={{-78,60},{-44,60}}, color={0,0,127}));
  connect(evaporator_Krad, evaporator.Krad)
    annotation (Line(points={{-78,-60},{-44,-60}}, color={0,0,127}));

  assert(evaporator.W_heating > 0 and evaporator.W_vap > 0,
    "The radiant evaporator must preheat the water and supply positive evaporation duty.");
  assert(steam_quality > 0 and steam_quality < 1,
    "The radiant evaporator outlet must be in the two-phase region.");
  assert(cold_out_pressure < cold_pressure and evaporator.pinch > 0,
    "The radiant evaporator must have a cold-side pressure drop and positive pinch.");

  annotation (
    experiment(StopTime=1, Tolerance=1e-6),
    Diagram(coordinateSystem(preserveAspectRatio=false, extent={{-260,-165},{185,185}})),
    Documentation(info="<html>
<p>Illustrative steady operating point with subcooled water entering at 130 bar absolute and 305 degC and leaving as a water-steam mixture.</p>
<p>The water outlet pressure identifies the cold-side friction coefficient and the flue-gas outlet temperature identifies the radiation coefficient.</p>
</html>"));
end RadiantEvaporator_reverse;
