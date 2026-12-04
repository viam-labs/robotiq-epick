package epick

import (
	"context"
	"fmt"
	"math"
	"sync/atomic"

	"go.viam.com/rdk/operation"
)

func checkPercentOpen(percentOpen float64) error {
	if math.IsNaN(percentOpen) || percentOpen < 0 || percentOpen > 1 {
		return fmt.Errorf("percent open must be between 0.0 and 1.0, got %v", percentOpen)
	}
	return nil
}

// grabVacuum is the vacuum level, in percent, that Grab's rPR value regulates to.
// rPR values below PressureMaxVacuum, including PressureContinuous, run at the device maximum.
func grabVacuum(grabPOS int) int {
	return 100 - max(grabPOS, int(PressureMaxVacuum))
}

// suctionPOS maps percentOpen onto an rPR value: grabPOS at 0, PressureRelease at 1, and
// (1 - percentOpen) of Grab's vacuum level in between, never weaker than PressureMinVacuum.
func suctionPOS(grabPOS int, percentOpen float64) int {
	switch {
	case percentOpen >= 1:
		return int(PressureRelease)
	case percentOpen <= 0:
		return grabPOS
	}
	pos := 100 - int(math.Round((1-percentOpen)*float64(grabVacuum(grabPOS))))
	return min(pos, max(int(PressureMinVacuum), grabPOS))
}

// percentOpenFromPOS maps a measured gPO value onto the percent open scale, clamped to [0, 1].
func percentOpenFromPOS(grabPOS, pos int) float64 {
	p := 1 - float64(100-pos)/float64(grabVacuum(grabPOS))
	return math.Min(1, math.Max(0, p))
}

// opTracker gives operations latest-wins ordering and a gap-free moving flag on top of a
// SingleOperationManager, which neither orders competing waiters nor reports one while it
// is between the cancelled operation and the next.
type opTracker struct {
	inflight atomic.Int32
	seq      atomic.Uint64
}

func (t *opTracker) start(ctx context.Context, mgr *operation.SingleOperationManager) (context.Context, func(), error) {
	t.inflight.Add(1)
	mine := t.seq.Add(1)
	ctx, done := mgr.New(ctx)
	finish := func() {
		done()
		t.inflight.Add(-1)
	}
	if t.seq.Load() != mine {
		finish()
		return nil, nil, context.Canceled
	}
	if err := ctx.Err(); err != nil {
		finish()
		return nil, nil, err
	}
	return ctx, finish, nil
}

func (t *opTracker) cancel(ctx context.Context, mgr *operation.SingleOperationManager) {
	t.seq.Add(1)
	mgr.CancelRunning(ctx)
}

func (t *opTracker) moving() bool {
	return t.inflight.Load() > 0
}
