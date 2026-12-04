package epick

import (
	"context"
	"fmt"
	"math"
	"sync"
	"sync/atomic"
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

// opTracker runs one operation at a time, latest wins: a new operation cancels the current one and
// waits for it to exit, and an operation that a newer one has overtaken never starts. Unlike
// operation.SingleOperationManager, an older caller can never cancel a newer one.
type opTracker struct {
	inflight atomic.Int32
	seq      atomic.Uint64
	mu       sync.Mutex
	cur      *trackedOp
}

type trackedOp struct {
	cancel context.CancelFunc
	done   chan struct{}
}

func (t *opTracker) start(ctx context.Context) (context.Context, func(), error) {
	t.inflight.Add(1)
	seq := t.seq.Add(1)
	t.mu.Lock()
	if t.seq.Load() != seq {
		t.mu.Unlock()
		t.inflight.Add(-1)
		return nil, nil, context.Canceled
	}
	prev := t.cur
	ctx, cancel := context.WithCancel(ctx)
	op := &trackedOp{cancel: cancel, done: make(chan struct{})}
	t.cur = op
	t.mu.Unlock()

	finish := func() {
		cancel()
		t.mu.Lock()
		if t.cur == op {
			t.cur = nil
		}
		t.mu.Unlock()
		close(op.done)
		t.inflight.Add(-1)
	}
	if prev != nil {
		prev.cancel()
		select {
		case <-prev.done:
		case <-ctx.Done():
			// prev may not have written its target yet, so hold the slot until it exits.
			go func() {
				<-prev.done
				finish()
			}()
			return nil, nil, ctx.Err()
		}
	}
	return ctx, finish, nil
}

// cancel stops the current operation, if any, keeps any older pending one from starting, and
// waits for it to exit or for ctx to end.
func (t *opTracker) cancel(ctx context.Context) {
	t.seq.Add(1)
	t.mu.Lock()
	op := t.cur
	t.mu.Unlock()
	if op == nil {
		return
	}
	op.cancel()
	select {
	case <-op.done:
	case <-ctx.Done():
	}
}

func (t *opTracker) moving() bool {
	return t.inflight.Load() > 0
}
