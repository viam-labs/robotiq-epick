package epick

import (
	"bufio"
	"context"
	"errors"
	"fmt"
	"net"
	"strconv"
	"strings"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"go.uber.org/goleak"
	pb "go.viam.com/api/component/gripper/v1"
	"go.viam.com/rdk/components/gripper"
	rdkgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/test"
)

// fakeURCap speaks the URCap socket protocol: it acks every SET, records it, and answers GETs
// from a register table.
type fakeURCap struct {
	ln    net.Listener
	mu    sync.Mutex
	sets  []string
	regs  map[string]int
	conns []net.Conn
	wg    sync.WaitGroup
	hold  *fakeHold
}

type fakeHold struct {
	reached chan struct{}
	release chan struct{}
}

func newFakeURCap(t *testing.T) *fakeURCap {
	t.Helper()
	ln, err := net.Listen("tcp", "127.0.0.1:0")
	test.That(t, err, test.ShouldBeNil)
	f := &fakeURCap{ln: ln, regs: map[string]int{"ACT": 1, "OBJ": 0, "POS": 100}}
	f.wg.Add(1)
	go func() {
		defer f.wg.Done()
		for {
			c, err := ln.Accept()
			if err != nil {
				return
			}
			f.mu.Lock()
			f.conns = append(f.conns, c)
			f.mu.Unlock()
			f.wg.Add(1)
			go f.serve(c)
		}
	}()
	return f
}

func (f *fakeURCap) serve(c net.Conn) {
	defer f.wg.Done()
	r := bufio.NewReader(c)
	for {
		line, err := r.ReadString('\n')
		if err != nil {
			return
		}
		fields := strings.Fields(line)
		if len(fields) < 2 {
			continue
		}
		f.mu.Lock()
		if h := f.hold; h != nil && fields[0] == "SET" {
			f.hold = nil
			f.mu.Unlock()
			close(h.reached)
			<-h.release
			f.mu.Lock()
		}
		reply := "ack"
		if fields[0] == "SET" && len(fields) == 3 {
			f.sets = append(f.sets, fields[1]+" "+fields[2])
			if v, err := strconv.Atoi(fields[2]); err == nil && fields[1] != "POS" {
				f.regs[fields[1]] = v
			}
		} else {
			reply = fmt.Sprintf("%s %d", fields[1], f.regs[fields[1]])
		}
		f.mu.Unlock()
		if _, err := c.Write([]byte(reply + "\n")); err != nil {
			return
		}
	}
}

func (f *fakeURCap) close() {
	_ = f.ln.Close()
	f.mu.Lock()
	for _, c := range f.conns {
		_ = c.Close()
	}
	f.mu.Unlock()
	f.wg.Wait()
}

// holdNextSet makes the server stall on the next SET it receives until release is called.
func (f *fakeURCap) holdNextSet() (reached <-chan struct{}, release func()) {
	h := &fakeHold{reached: make(chan struct{}), release: make(chan struct{})}
	f.mu.Lock()
	f.hold = h
	f.mu.Unlock()
	return h.reached, func() { close(h.release) }
}

func (f *fakeURCap) setReg(reg string, v int) {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.regs[reg] = v
}

func (f *fakeURCap) writes() []string {
	f.mu.Lock()
	defer f.mu.Unlock()
	return append([]string(nil), f.sets...)
}

func (f *fakeURCap) reset() {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.sets = nil
}

func (f *fakeURCap) waitForWrites(t *testing.T, n int) {
	t.Helper()
	deadline := time.Now().Add(5 * time.Second)
	for len(f.writes()) < n {
		if time.Now().After(deadline) {
			t.Fatalf("timed out waiting for %d writes, have %v", n, f.writes())
		}
		time.Sleep(time.Millisecond)
	}
}

func newFakeEPick(t *testing.T, cfg *Config) (*epickGripper, *fakeURCap, func()) {
	t.Helper()
	f := newFakeURCap(t)
	conn, err := net.Dial("tcp", f.ln.Addr().String())
	test.That(t, err, test.ShouldBeNil)
	g := &epickGripper{
		conf:     cfg,
		logger:   logging.NewTestLogger(t),
		addr:     f.ln.Addr().String(),
		requests: make(chan socketRequest),
		quit:     make(chan struct{}),
		done:     make(chan struct{}),
	}
	go g.ioLoop(conn)
	var once sync.Once
	closeAll := func() {
		once.Do(func() {
			test.That(t, g.Close(context.Background()), test.ShouldBeNil)
			f.close()
		})
	}
	t.Cleanup(closeAll)
	return g, f, closeAll
}

// grabWrites is what Grab writes with the default config.
var grabWrites = []string{"ACT 1", "GTO 0", "MOD 1", "POS 0", "SPE 0", "FOR 90", "GTO 1"}

var releaseWrites = []string{"ACT 1", "GTO 0", "POS 100", "GTO 1"}

func moving(t *testing.T, g interface {
	IsMoving(context.Context) (bool, error)
},
) bool {
	t.Helper()
	m, err := g.IsMoving(context.Background())
	test.That(t, err, test.ShouldBeNil)
	return m
}

func waitResult(t *testing.T, ch <-chan error) error {
	t.Helper()
	select {
	case err := <-ch:
		return err
	case <-time.After(time.Second):
		t.Fatal("call did not return promptly")
		return nil
	}
}

var blocking = map[string]interface{}{"blocking": true}

func concat(parts ...[]string) []string {
	var out []string
	for _, p := range parts {
		out = append(out, p...)
	}
	return out
}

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

// TestServerFallsBackToGrabAndOpen drives the EPick through rdk's gripper gRPC service, the
// same handler viam-server runs, to prove SetPercentOpen lands on Grab and Open.
func TestServerFallsBackToGrabAndOpen(t *testing.T) {
	ctx := context.Background()
	g, f, _ := newFakeEPick(t, &Config{})
	name := gripper.Named("epick")
	coll, err := resource.NewAPIResourceCollection(gripper.API, map[resource.Name]gripper.Gripper{name: g})
	test.That(t, err, test.ShouldBeNil)
	srv := gripper.NewRPCServiceServer(coll, logging.NewTestLogger(t)).(pb.GripperServiceServer)

	props, err := srv.GetProperties(ctx, &pb.GetPropertiesRequest{Name: name.ShortName()})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, props.PercentOpenSupported, test.ShouldBeFalse)

	_, err = srv.SetPercentOpen(ctx, &pb.SetPercentOpenRequest{Name: name.ShortName(), PercentOpen: 0.2})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, f.writes(), test.ShouldResemble, grabWrites)

	f.reset()
	f.setReg("OBJ", int(ObjNoObject))
	_, err = srv.SetPercentOpen(ctx, &pb.SetPercentOpenRequest{Name: name.ShortName(), PercentOpen: 0.8})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, f.writes(), test.ShouldResemble, releaseWrites)

	_, err = srv.GetPercentOpen(ctx, &pb.GetPercentOpenRequest{Name: name.ShortName()})
	test.That(t, rdkgrpc.IsUnimplementedError(err), test.ShouldBeTrue)
}

func TestGrabSupersede(t *testing.T) {
	g, f, _ := newFakeEPick(t, &Config{})

	errA := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), blocking)
		errA <- err
	}()
	f.waitForWrites(t, 7)
	test.That(t, moving(t, g), test.ShouldBeTrue)

	// The handover from A to B must never show IsMoving false.
	var sawStill atomic.Bool
	stopPoll := make(chan struct{})
	pollDone := make(chan struct{})
	go func() {
		defer close(pollDone)
		for {
			select {
			case <-stopPoll:
				return
			default:
			}
			if m, _ := g.IsMoving(context.Background()); !m {
				sawStill.Store(true)
			}
		}
	}()

	ctxB, cancelB := context.WithCancel(context.Background())
	defer cancelB()
	errB := make(chan error, 1)
	go func() {
		_, err := g.Grab(ctxB, blocking)
		errB <- err
	}()

	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	f.waitForWrites(t, 14)
	close(stopPoll)
	<-pollDone
	test.That(t, sawStill.Load(), test.ShouldBeFalse)
	test.That(t, f.writes(), test.ShouldResemble, concat(grabWrites, grabWrites))

	cancelB()
	test.That(t, errors.Is(waitResult(t, errB), context.Canceled), test.ShouldBeTrue)
	test.That(t, f.writes(), test.ShouldHaveLength, 14)
	test.That(t, moving(t, g), test.ShouldBeFalse)
}

func TestOpenAndGrabSupersedeEachOther(t *testing.T) {
	g, f, _ := newFakeEPick(t, &Config{})

	grabErr := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), blocking)
		grabErr <- err
	}()
	f.waitForWrites(t, 7)

	// OBJ stays 0, so Open blocks waiting for "no object" until it is superseded.
	openErr := make(chan error, 1)
	go func() { openErr <- g.Open(context.Background(), nil) }()
	test.That(t, errors.Is(waitResult(t, grabErr), context.Canceled), test.ShouldBeTrue)
	f.waitForWrites(t, 11)

	grabErr2 := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), blocking)
		grabErr2 <- err
	}()
	test.That(t, errors.Is(waitResult(t, openErr), context.Canceled), test.ShouldBeTrue)
	f.waitForWrites(t, 18)
	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, errors.Is(waitResult(t, grabErr2), context.Canceled), test.ShouldBeTrue)

	test.That(t, f.writes(), test.ShouldResemble, concat(grabWrites, releaseWrites, grabWrites, []string{"GTO 0"}))
	test.That(t, moving(t, g), test.ShouldBeFalse)
}

func TestGrabContextCancel(t *testing.T) {
	g, f, _ := newFakeEPick(t, &Config{})
	ctx, cancel := context.WithCancel(context.Background())
	errA := make(chan error, 1)
	go func() {
		_, err := g.Grab(ctx, blocking)
		errA <- err
	}()
	f.waitForWrites(t, 7)
	cancel()
	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	test.That(t, f.writes(), test.ShouldResemble, grabWrites)
	test.That(t, moving(t, g), test.ShouldBeFalse)
}

func TestStopCancelsGrab(t *testing.T) {
	g, f, _ := newFakeEPick(t, &Config{})
	errA := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), blocking)
		errA <- err
	}()
	f.waitForWrites(t, 7)
	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	test.That(t, f.writes(), test.ShouldResemble, concat(grabWrites, []string{"GTO 0"}))
	test.That(t, moving(t, g), test.ShouldBeFalse)
}

// grabOrOpen calls a blocking Grab for even i and Open for odd i.
func grabOrOpen(g gripper.Gripper, i int) error {
	if i%2 == 0 {
		_, err := g.Grab(context.Background(), blocking)
		return err
	}
	return g.Open(context.Background(), nil)
}

func TestGrabOpenRapid(t *testing.T) {
	defer goleak.VerifyNone(t, goleak.IgnoreCurrent())
	g, f, closeAll := newFakeEPick(t, &Config{})

	// OBJ stays 0: a blocking Grab and Open both wait until superseded.
	const n = 300
	errs := make([]chan error, n)
	want := 0
	for i := range n {
		errs[i] = make(chan error, 1)
		go func(ch chan error, i int) { ch <- grabOrOpen(g, i) }(errs[i], i)
		want += len(grabWrites)
		if i%2 == 1 {
			want += len(releaseWrites) - len(grabWrites)
		}
		f.waitForWrites(t, want)
		if i > 0 {
			test.That(t, errors.Is(waitResult(t, errs[i-1]), context.Canceled), test.ShouldBeTrue)
		}
	}
	writes := f.writes()
	test.That(t, writes[len(writes)-len(releaseWrites):], test.ShouldResemble, releaseWrites)
	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, errors.Is(waitResult(t, errs[n-1]), context.Canceled), test.ShouldBeTrue)
	test.That(t, moving(t, g), test.ShouldBeFalse)

	// With OBJ at "no object" Open returns at once, and a non-blocking Grab always does.
	f.setReg("OBJ", int(ObjNoObject))
	var wg sync.WaitGroup
	for w := range 8 {
		wg.Add(1)
		go func() {
			defer wg.Done()
			for i := range 40 {
				var err error
				if (w+i)%2 == 0 {
					_, err = g.Grab(context.Background(), nil)
				} else {
					err = g.Open(context.Background(), nil)
				}
				if err != nil && !errors.Is(err, context.Canceled) {
					t.Errorf("unexpected error: %v", err)
				}
			}
		}()
	}
	wg.Wait()
	test.That(t, moving(t, g), test.ShouldBeFalse)
	closeAll()
}

func waitEntered(t *testing.T, ops *opTracker, n uint64) {
	t.Helper()
	deadline := time.Now().Add(5 * time.Second)
	for ops.seq.Load() < n {
		if time.Now().After(deadline) {
			t.Fatalf("timed out waiting for call %d to enter", n)
		}
		time.Sleep(time.Millisecond)
	}
}

func TestOlderWaiterCannotCancelNewer(t *testing.T) {
	g, f, _ := newFakeEPick(t, &Config{})
	f.setReg("OBJ", int(ObjNoObject))

	// A stalls mid-write; B (Open) and C (Grab) queue behind it. Only C may run after A.
	reached, release := f.holdNextSet()
	errA := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), blocking)
		errA <- err
	}()
	<-reached

	errB := make(chan error, 1)
	go func() { errB <- g.Open(context.Background(), nil) }()
	waitEntered(t, &g.ops, 2)
	errC := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), nil)
		errC <- err
	}()
	waitEntered(t, &g.ops, 3)
	release()

	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	test.That(t, errors.Is(waitResult(t, errB), context.Canceled), test.ShouldBeTrue)
	test.That(t, waitResult(t, errC), test.ShouldBeNil)
	test.That(t, f.writes(), test.ShouldResemble, concat(grabWrites, grabWrites))
	test.That(t, moving(t, g), test.ShouldBeFalse)
}

func TestBurstBehindHeldCall(t *testing.T) {
	defer goleak.VerifyNone(t, goleak.IgnoreCurrent())
	g, f, closeAll := newFakeEPick(t, &Config{})
	f.setReg("OBJ", int(ObjNoObject))

	reached, release := f.holdNextSet()
	errA := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), blocking)
		errA <- err
	}()
	<-reached

	// Alternate Open and Grab, ending on Open, behind the stalled Grab.
	const n = 50
	errs := make([]chan error, n)
	for i := range n {
		errs[i] = make(chan error, 1)
		go func(ch chan error, i int) {
			if i%2 == 0 {
				ch <- g.Open(context.Background(), nil)
				return
			}
			_, err := g.Grab(context.Background(), nil)
			ch <- err
		}(errs[i], n-1-i)
		waitEntered(t, &g.ops, uint64(i+2))
	}
	release()

	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	for i := range n - 1 {
		test.That(t, errors.Is(waitResult(t, errs[i]), context.Canceled), test.ShouldBeTrue)
	}
	test.That(t, waitResult(t, errs[n-1]), test.ShouldBeNil)
	test.That(t, f.writes(), test.ShouldResemble, concat(grabWrites, releaseWrites))
	test.That(t, moving(t, g), test.ShouldBeFalse)
	closeAll()
}

func TestSimGrabSupersedeAndStop(t *testing.T) {
	g := newTestSimGripper(t, time.Minute)

	errA := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), blocking)
		errA <- err
	}()
	waitEntered(t, &g.ops, 1)
	errB := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), blocking)
		errB <- err
	}()
	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	test.That(t, moving(t, g), test.ShouldBeTrue)

	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, errors.Is(waitResult(t, errB), context.Canceled), test.ShouldBeTrue)
	test.That(t, moving(t, g), test.ShouldBeFalse)
	test.That(t, isHolding(t, g), test.ShouldBeFalse)
}

func TestSimBurstBehindHeldCall(t *testing.T) {
	g := newTestSimGripper(t, 500*time.Millisecond)

	errA := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), blocking)
		errA <- err
	}()
	waitEntered(t, &g.ops, 1)

	// Blocking Grabs only: the sim does not stall A, so a queued call can start, and only a call
	// that blocks is sure to be cancelled by the next one.
	const n = 50
	errs := make([]chan error, n)
	for i := range n {
		errs[i] = make(chan error, 1)
		go func(ch chan error) {
			_, err := g.Grab(context.Background(), blocking)
			ch <- err
		}(errs[i])
		waitEntered(t, &g.ops, uint64(i+2))
	}

	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	for i := range n - 1 {
		test.That(t, errors.Is(waitResult(t, errs[i]), context.Canceled), test.ShouldBeTrue)
	}
	select {
	case err := <-errs[n-1]:
		test.That(t, err, test.ShouldBeNil)
	case <-time.After(5 * time.Second):
		t.Fatal("last call did not return")
	}
	test.That(t, isHolding(t, g), test.ShouldBeTrue)
	test.That(t, moving(t, g), test.ShouldBeFalse)
}
