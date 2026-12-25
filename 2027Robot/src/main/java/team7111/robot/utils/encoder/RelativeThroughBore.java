package team7111.robot.utils.encoder;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.hardware.rotation.QuadratureEncoder;

public class RelativeThroughBore implements GenericEncoder {

    private QuadratureEncoder encoder;
    private double offset = 0;

    private double conversionFactor = 1;

    public RelativeThroughBore(int channelA, int channelB, boolean isCCW, double conversionFactor, double offset) {
        encoder = new QuadratureEncoder(channelA, channelB);
        encoder.setDistancePerPulse(conversionFactor);
        encoder.setReverseDirection(!isCCW);
        this.conversionFactor = conversionFactor;
        this.offset = offset;
    }

    @Override
    public Rotation2d getPosition() {
       return Rotation2d.fromDegrees((((double)encoder.get() / 2048.0) * 1/conversionFactor) * 360 + offset);
    }

    @Override
    public void setPosition(Rotation2d desired) {
        encoder.reset();
    }
}
