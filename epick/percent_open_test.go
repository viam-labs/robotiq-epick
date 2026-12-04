package epick

import (
	"context"
	"testing"

	"go.viam.com/rdk/components/gripper"
	rdkgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/test"
)

func TestPercentOpenUnsupported(t *testing.T) {
	ctx := context.Background()
	for name, g := range map[string]gripper.Gripper{
		"epick":     &epickGripper{},
		"simulated": newTestSimGripper(t, 0),
	} {
		t.Run(name, func(t *testing.T) {
			props, err := g.Properties(ctx, nil)
			test.That(t, err, test.ShouldBeNil)
			test.That(t, props.PercentOpenSupported, test.ShouldBeFalse)

			err = g.SetPercentOpen(ctx, 0.5, nil)
			test.That(t, rdkgrpc.IsUnimplementedError(err), test.ShouldBeTrue)

			_, err = g.PercentOpen(ctx, nil)
			test.That(t, rdkgrpc.IsUnimplementedError(err), test.ShouldBeTrue)
		})
	}
}
