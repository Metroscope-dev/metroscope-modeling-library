within MetroscopeModelingLibrary.FlueGases.Machines;
model InletGuideVanes

  import MetroscopeModelingLibrary.Utilities.Units;

  // Failure modes
  parameter Boolean faulty = false;
  Units.Percentage Qv_decrease "Percentage decrease in volumetric flow rate";

  BaseClasses.IsoPHFlowModel isoPHFlowModel annotation (Placement(transformation(extent={{-10,-10},{10,10}})));
  Connectors.Inlet C_in annotation (Placement(transformation(extent={{-60,-10},{-40,10}}), iconTransformation(extent={{-60,-10},{-40,10}})));
  Connectors.Outlet C_out annotation (Placement(transformation(extent={{40,-10},{60,10}}), iconTransformation(extent={{40,-10},{60,10}})));
  Utilities.Interfaces.RealInput Opening(
    unit="1",
    min=0.,
    max=1.,
    nominal=0.5) annotation (Placement(transformation(
        extent={{-4,-4},{4,4}},
        rotation=270,
        origin={0,82}), iconTransformation(
        extent={{-4,-4},{4,4}},
        rotation=270,
        origin={0,80})));
  Utilities.Interfaces.GenericReal Qv(
    unit="m3/s",
    min=0,
    nominal=500,
    start=500) "Volumetric flow rate before fault reduction" annotation (Placement(transformation(
        extent={{-4,-4},{4,4}},
        rotation=180,
        origin={-42,-60}), iconTransformation(
        extent={{-4,-4},{4,4}},
        rotation=180,
        origin={-42,-60})));
equation

  // Failure modes
  if not faulty then
    Qv_decrease = 0;
  else
    assert(Qv_decrease >= 0 and Qv_decrease < 100,
      "Qv_decrease must be in [0, 100) percent. At 100% the nominal flow cannot be inferred.");
  end if;

  Qv*(1-Qv_decrease/100) = isoPHFlowModel.Qv_in;

  connect(isoPHFlowModel.C_in, C_in) annotation (Line(points={{-10,0},{-50,0},{-50,0}}, color={95,95,95}));
  connect(isoPHFlowModel.C_out, C_out) annotation (Line(points={{10,0},{30,0},{30,0},{50,0}}, color={95,95,95}));
  annotation (Icon(coordinateSystem(initialScale=0.2),
                   graphics={
        Polygon(
          points={{-36,80},{36,80},{40,76},{40,-76},{36,-80},{-36,-80},{-40,-76},{-40,76},{-36,80}},
          lineColor={95,95,95},
          fillColor={175,175,175},
          fillPattern=FillPattern.Solid,
          smooth=Smooth.Bezier,
          lineThickness=1),
        Polygon(
          points={{53,26},{-13,52},{-33,64},{-29,44},{53,26}},
          lineColor={0,0,0},
          fillColor={95,95,95},
          fillPattern=FillPattern.Solid,
          smooth=Smooth.Bezier),
        Polygon(
          points={{53,-6},{-13,20},{-33,32},{-29,12},{53,-6}},
          lineColor={0,0,0},
          fillColor={95,95,95},
          fillPattern=FillPattern.Solid,
          smooth=Smooth.Bezier),
        Polygon(
          points={{53,-38},{-13,-12},{-33,0},{-29,-20},{53,-38}},
          lineColor={0,0,0},
          fillColor={95,95,95},
          fillPattern=FillPattern.Solid,
          smooth=Smooth.Bezier),
        Polygon(
          points={{53,-68},{-13,-42},{-33,-30},{-29,-50},{53,-68}},
          lineColor={0,0,0},
          fillColor={95,95,95},
          fillPattern=FillPattern.Solid,
          smooth=Smooth.Bezier)}), Diagram(coordinateSystem(initialScale=0.2)));
end InletGuideVanes;
