package epick

import (
	"context"
	"sync"
	"sync/atomic"
)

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
