//package org.firstinspires.ftc.teamcode.pedro.Tunner;
//
//import com.bylazar.field.FieldManager;
//import com.bylazar.field.PanelsField;
//import com.bylazar.field.Style;
//
//import java.util.ArrayList;
//import java.util.List;
//import com.pedropathing.localization.*;
//
//public class Drawing {
//    public static final double ROBOT_RADIUS = 9; // inches
//
//    private static final FieldManager field = PanelsField.INSTANCE.getField();
//    private static final Style robotStyle = new Style("", "#3F51B5", 0.75);
//    private static final Style trailStyle = new Style("", "#4CAF50", 0.75);
//
//    private static final List<double[]> trail = new ArrayList<>();
//
//    public static void init() {
//        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
//        trail.clear();
//    }
//
//    /** x, y in inches (Pedro coordinates), heading in radians */
//    public static void draw(double x, double y, double heading) {
//        if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(heading)) return;
//
//        // trail
//        trail.add(new double[]{x, y});
//        if (trail.size() > 200) trail.remove(0);
//        field.setStyle(trailStyle);
//        for (double[] p : trail) {
//            field.moveCursor(p[0], p[1]);
//            field.circle(1);
//        }
//
//        // robot body
//        field.setStyle(robotStyle);
//        field.moveCursor(x, y);
//        field.circle(ROBOT_RADIUS);
//
//        // heading line
//        double hx = Math.cos(heading) * ROBOT_RADIUS;
//        double hy = Math.sin(heading) * ROBOT_RADIUS;
//        field.moveCursor(x + hx / 2, y + hy / 2);
//        field.line(x + hx, y + hy);
//
//        field.update();
//    }
//}