package epick

import (
	"bufio"
	"context"
	"errors"
	"fmt"
	"math"
	"net"
	"strconv"
	"strings"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"go.uber.org/goleak"
	"go.viam.com/rdk/logging"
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

func suctionWrites(pos int, forVal string) []string {
	return []string{"ACT 1", "GTO 0", "MOD 1", "POS " + strconv.Itoa(pos), "SPE 0", "FOR " + forVal, "GTO 1"}
}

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

func TestSuctionPOS(t *testing.T) {
	for _, tc := range []struct {
		grabPOS     int
		percentOpen float64
		want        int
	}{
		{0, 0, 0},
		{0, 0.5, 61},
		{0, 0.2, 38},
		{0, 1e-9, int(PressureMaxVacuum)},
		{0, 0.87, 90},
		{0, 0.99, int(PressureMinVacuum)},
		{0, 1, int(PressureRelease)},
		{40, 0, 40},
		{40, 0.5, 70},
		{40, 0.99, int(PressureMinVacuum)},
		{40, 1, int(PressureRelease)},
		{10, 0.5, 61},
	} {
		test.That(t, suctionPOS(tc.grabPOS, tc.percentOpen), test.ShouldEqual, tc.want)
	}
}

func TestPercentOpenFromPOS(t *testing.T) {
	test.That(t, percentOpenFromPOS(0, 100), test.ShouldEqual, 1.0)
	test.That(t, percentOpenFromPOS(0, 120), test.ShouldEqual, 1.0)
	test.That(t, percentOpenFromPOS(0, 61), test.ShouldAlmostEqual, 0.5)
	test.That(t, percentOpenFromPOS(0, 22), test.ShouldEqual, 0.0)
	test.That(t, percentOpenFromPOS(0, 0), test.ShouldEqual, 0.0)
	test.That(t, percentOpenFromPOS(40, 70), test.ShouldAlmostEqual, 0.5)
	test.That(t, percentOpenFromPOS(40, 30), test.ShouldEqual, 0.0)
	for _, p := range []float64{0, 0.25, 0.5, 0.75} {
		test.That(t, percentOpenFromPOS(0, suctionPOS(0, p)), test.ShouldAlmostEqual, p, 0.01)
	}
}

func TestSetPercentOpenMatchesGrabAndOpen(t *testing.T) {
	for _, tc := range []struct {
		name    string
		cfg     *Config
		grabPOS int
		forVal  string
		halfPOS int
	}{
		{"default", &Config{}, 0, "90", 61},
		{"advanced", &Config{Mode: "advanced", MaxPressurePct: 60, MinPressurePct: 40}, 40, "60", 70},
	} {
		t.Run(tc.name, func(t *testing.T) {
			ctx := context.Background()
			g, f, _ := newFakeEPick(t, tc.cfg)

			_, err := g.Grab(ctx, nil)
			test.That(t, err, test.ShouldBeNil)
			grab := f.writes()
			test.That(t, grab, test.ShouldResemble, suctionWrites(tc.grabPOS, tc.forVal))

			f.reset()
			f.setReg("OBJ", int(ObjDetectedMax))
			test.That(t, g.SetPercentOpen(ctx, 0, nil), test.ShouldBeNil)
			test.That(t, f.writes(), test.ShouldResemble, grab)

			f.reset()
			test.That(t, g.SetPercentOpen(ctx, 0.5, nil), test.ShouldBeNil)
			test.That(t, f.writes(), test.ShouldResemble, suctionWrites(tc.halfPOS, tc.forVal))

			f.reset()
			f.setReg("OBJ", int(ObjNoObject))
			test.That(t, g.Open(ctx, nil), test.ShouldBeNil)
			open := f.writes()
			test.That(t, open, test.ShouldResemble, releaseWrites)

			f.reset()
			test.That(t, g.SetPercentOpen(ctx, 1, nil), test.ShouldBeNil)
			test.That(t, f.writes(), test.ShouldResemble, open)
			test.That(t, moving(t, g), test.ShouldBeFalse)
		})
	}
}

func TestPercentOpenReadback(t *testing.T) {
	ctx := context.Background()
	g, f, _ := newFakeEPick(t, &Config{Mode: "advanced", MaxPressurePct: 60})
	for pos, want := range map[int]float64{100: 1, 101: 1, 99: 59.0 / 60, 70: 0.5, 40: 0, 22: 0} {
		f.setReg("POS", pos)
		got, err := g.PercentOpen(ctx, nil)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, got, test.ShouldAlmostEqual, want)
	}
}

func TestSetPercentOpenRange(t *testing.T) {
	ctx := context.Background()
	g, f, _ := newFakeEPick(t, &Config{})
	sim := newTestSimGripper(t, 0)
	for _, p := range []float64{math.NaN(), -0.01, 1.01, math.Inf(1)} {
		test.That(t, g.SetPercentOpen(ctx, p, nil), test.ShouldNotBeNil)
		test.That(t, sim.SetPercentOpen(ctx, p, nil), test.ShouldNotBeNil)
	}
	test.That(t, f.writes(), test.ShouldBeEmpty)
}

func TestPropertiesSupported(t *testing.T) {
	ctx := context.Background()
	props, err := (&epickGripper{}).Properties(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, props.PercentOpenSupported, test.ShouldBeTrue)
	props, err = newTestSimGripper(t, 0).Properties(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, props.PercentOpenSupported, test.ShouldBeTrue)
}

func TestSetPercentOpenSupersede(t *testing.T) {
	g, f, _ := newFakeEPick(t, &Config{})

	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 0.5, nil) }()
	f.waitForWrites(t, 7)
	test.That(t, moving(t, g), test.ShouldBeTrue)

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
	go func() { errB <- g.SetPercentOpen(ctxB, 0.2, nil) }()

	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	f.waitForWrites(t, 14)
	close(stopPoll)
	<-pollDone
	test.That(t, sawStill.Load(), test.ShouldBeFalse)
	test.That(t, f.writes(), test.ShouldResemble, append(suctionWrites(61, "90"), suctionWrites(38, "90")...))

	cancelB()
	test.That(t, errors.Is(waitResult(t, errB), context.Canceled), test.ShouldBeTrue)
	test.That(t, f.writes(), test.ShouldHaveLength, 14)
	test.That(t, moving(t, g), test.ShouldBeFalse)
}

func TestSetPercentOpenSupersedesGrabAndOpen(t *testing.T) {
	g, f, _ := newFakeEPick(t, &Config{})

	grabErr := make(chan error, 1)
	go func() {
		_, err := g.Grab(context.Background(), map[string]interface{}{"blocking": true})
		grabErr <- err
	}()
	f.waitForWrites(t, 7)
	setErr := make(chan error, 1)
	go func() { setErr <- g.SetPercentOpen(context.Background(), 0.5, nil) }()
	test.That(t, errors.Is(waitResult(t, grabErr), context.Canceled), test.ShouldBeTrue)
	f.waitForWrites(t, 14)

	openErr := make(chan error, 1)
	go func() { openErr <- g.Open(context.Background(), nil) }()
	test.That(t, errors.Is(waitResult(t, setErr), context.Canceled), test.ShouldBeTrue)
	f.waitForWrites(t, 18)
	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, errors.Is(waitResult(t, openErr), context.Canceled), test.ShouldBeTrue)

	want := append(suctionWrites(0, "90"), suctionWrites(61, "90")...)
	want = append(want, releaseWrites...)
	test.That(t, f.writes(), test.ShouldResemble, append(want, "GTO 0"))
}

func TestSetPercentOpenContextCancel(t *testing.T) {
	g, f, _ := newFakeEPick(t, &Config{})
	ctx, cancel := context.WithCancel(context.Background())
	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(ctx, 0.5, nil) }()
	f.waitForWrites(t, 7)
	cancel()
	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	test.That(t, f.writes(), test.ShouldResemble, suctionWrites(61, "90"))
	test.That(t, moving(t, g), test.ShouldBeFalse)
}

func TestStopCancelsSetPercentOpen(t *testing.T) {
	g, f, _ := newFakeEPick(t, &Config{})
	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 0.5, nil) }()
	f.waitForWrites(t, 7)
	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	test.That(t, f.writes(), test.ShouldResemble, append(suctionWrites(61, "90"), "GTO 0"))
	test.That(t, moving(t, g), test.ShouldBeFalse)
}

func TestSetPercentOpenRapid(t *testing.T) {
	defer goleak.VerifyNone(t, goleak.IgnoreCurrent())
	g, f, closeAll := newFakeEPick(t, &Config{})

	const n = 300
	errs := make([]chan error, n)
	var last float64
	for i := range n {
		last = float64(i%10) / 10
		errs[i] = make(chan error, 1)
		go func(ch chan error, p float64) { ch <- g.SetPercentOpen(context.Background(), p, nil) }(errs[i], last)
		f.waitForWrites(t, 7*(i+1))
		if i > 0 {
			test.That(t, errors.Is(waitResult(t, errs[i-1]), context.Canceled), test.ShouldBeTrue)
		}
	}
	writes := f.writes()
	test.That(t, writes[len(writes)-4], test.ShouldEqual, "POS "+strconv.Itoa(suctionPOS(0, last)))
	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, errors.Is(waitResult(t, errs[n-1]), context.Canceled), test.ShouldBeTrue)
	test.That(t, moving(t, g), test.ShouldBeFalse)

	f.setReg("OBJ", int(ObjDetectedMax))
	var wg sync.WaitGroup
	for w := range 8 {
		wg.Add(1)
		go func() {
			defer wg.Done()
			for i := range 40 {
				err := g.SetPercentOpen(context.Background(), float64((w+i)%10)/10, nil)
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

func TestSimSetPercentOpen(t *testing.T) {
	ctx := context.Background()
	g := newTestSimGripper(t, 0)

	readback := func() float64 {
		p, err := g.PercentOpen(ctx, nil)
		test.That(t, err, test.ShouldBeNil)
		return p
	}
	test.That(t, readback(), test.ShouldEqual, 1.0)
	for _, p := range []float64{0, 0.25, 0.5, 0.75} {
		test.That(t, g.SetPercentOpen(ctx, p, nil), test.ShouldBeNil)
		test.That(t, readback(), test.ShouldAlmostEqual, p, 0.01)
		test.That(t, isHolding(t, g), test.ShouldBeTrue)
	}
	test.That(t, g.SetPercentOpen(ctx, 1, nil), test.ShouldBeNil)
	test.That(t, readback(), test.ShouldEqual, 1.0)
	test.That(t, isHolding(t, g), test.ShouldBeFalse)

	_, err := g.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, readback(), test.ShouldEqual, 0.0)
	test.That(t, g.Open(ctx, nil), test.ShouldBeNil)
	test.That(t, readback(), test.ShouldEqual, 1.0)
}

func TestSimSetPercentOpenSupersedeAndStop(t *testing.T) {
	g := newTestSimGripper(t, time.Minute)

	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 0.5, nil) }()
	for !moving(t, g) {
		time.Sleep(time.Millisecond)
	}
	errB := make(chan error, 1)
	go func() { errB <- g.SetPercentOpen(context.Background(), 0.2, nil) }()
	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	test.That(t, moving(t, g), test.ShouldBeTrue)
	for {
		p, err := g.PercentOpen(context.Background(), nil)
		test.That(t, err, test.ShouldBeNil)
		if math.Abs(p-0.2) < 0.01 {
			break
		}
		time.Sleep(time.Millisecond)
	}

	test.That(t, g.Stop(context.Background(), nil), test.ShouldBeNil)
	test.That(t, errors.Is(waitResult(t, errB), context.Canceled), test.ShouldBeTrue)
	test.That(t, moving(t, g), test.ShouldBeFalse)
	test.That(t, isHolding(t, g), test.ShouldBeFalse)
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
	f.setReg("OBJ", int(ObjDetectedMax))

	reached, release := f.holdNextSet()
	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 0.5, nil) }()
	<-reached

	errB := make(chan error, 1)
	go func() { errB <- g.SetPercentOpen(context.Background(), 0.2, nil) }()
	waitEntered(t, &g.ops, 2)
	errC := make(chan error, 1)
	go func() { errC <- g.SetPercentOpen(context.Background(), 0.8, nil) }()
	waitEntered(t, &g.ops, 3)
	release()

	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	test.That(t, errors.Is(waitResult(t, errB), context.Canceled), test.ShouldBeTrue)
	test.That(t, waitResult(t, errC), test.ShouldBeNil)
	test.That(t, f.writes(), test.ShouldResemble, append(suctionWrites(61, "90"), suctionWrites(suctionPOS(0, 0.8), "90")...))
	test.That(t, moving(t, g), test.ShouldBeFalse)
}

func TestBurstBehindHeldCall(t *testing.T) {
	defer goleak.VerifyNone(t, goleak.IgnoreCurrent())
	g, f, closeAll := newFakeEPick(t, &Config{})
	f.setReg("OBJ", int(ObjDetectedMax))

	reached, release := f.holdNextSet()
	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 0.5, nil) }()
	<-reached

	const n = 50
	errs := make([]chan error, n)
	targets := make([]float64, n)
	for i := range n {
		targets[i] = float64(i%9) / 10
		errs[i] = make(chan error, 1)
		go func(ch chan error, p float64) { ch <- g.SetPercentOpen(context.Background(), p, nil) }(errs[i], targets[i])
		waitEntered(t, &g.ops, uint64(i+2))
	}
	release()

	test.That(t, errors.Is(waitResult(t, errA), context.Canceled), test.ShouldBeTrue)
	for i := range n - 1 {
		test.That(t, errors.Is(waitResult(t, errs[i]), context.Canceled), test.ShouldBeTrue)
	}
	test.That(t, waitResult(t, errs[n-1]), test.ShouldBeNil)
	test.That(t, f.writes(), test.ShouldResemble, append(suctionWrites(61, "90"), suctionWrites(suctionPOS(0, targets[n-1]), "90")...))
	test.That(t, moving(t, g), test.ShouldBeFalse)
	closeAll()
}

func TestSimBurstBehindHeldCall(t *testing.T) {
	g := newTestSimGripper(t, 500*time.Millisecond)

	errA := make(chan error, 1)
	go func() { errA <- g.SetPercentOpen(context.Background(), 0.5, nil) }()
	waitEntered(t, &g.ops, 1)

	const n = 50
	errs := make([]chan error, n)
	var last float64
	for i := range n {
		last = float64(i%9) / 10
		errs[i] = make(chan error, 1)
		go func(ch chan error, p float64) { ch <- g.SetPercentOpen(context.Background(), p, nil) }(errs[i], last)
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
	p, err := g.PercentOpen(context.Background(), nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, p, test.ShouldAlmostEqual, last, 0.01)
	test.That(t, moving(t, g), test.ShouldBeFalse)
}
