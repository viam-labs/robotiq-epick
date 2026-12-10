package epick

import (
	"bufio"
	"context"
	"net"
	"strings"
	"sync"
	"testing"

	pb "go.viam.com/api/component/gripper/v1"
	"go.viam.com/rdk/components/gripper"
	rdkgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/resource"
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

// fakeURCap speaks the URCap socket protocol: it acks and records every SET and answers every
// GET with OBJ's "no object" value, so Open's wait for release returns at once.
type fakeURCap struct {
	ln   net.Listener
	wg   sync.WaitGroup
	mu   sync.Mutex
	sets []string
	conn net.Conn
}

func newFakeURCap(t *testing.T) *fakeURCap {
	t.Helper()
	ln, err := net.Listen("tcp", "127.0.0.1:0")
	test.That(t, err, test.ShouldBeNil)
	f := &fakeURCap{ln: ln}
	f.wg.Add(1)
	go func() {
		defer f.wg.Done()
		c, err := ln.Accept()
		if err != nil {
			return
		}
		f.mu.Lock()
		f.conn = c
		f.mu.Unlock()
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
			reply := fields[1] + " 3"
			if fields[0] == "SET" {
				f.mu.Lock()
				f.sets = append(f.sets, strings.Join(fields[1:], " "))
				f.mu.Unlock()
				reply = "ack"
			}
			if _, err := c.Write([]byte(reply + "\n")); err != nil {
				return
			}
		}
	}()
	return f
}

func (f *fakeURCap) takeWrites() []string {
	f.mu.Lock()
	defer f.mu.Unlock()
	w := f.sets
	f.sets = nil
	return w
}

func (f *fakeURCap) close() {
	_ = f.ln.Close()
	f.mu.Lock()
	if f.conn != nil {
		_ = f.conn.Close()
	}
	f.mu.Unlock()
	f.wg.Wait()
}

// TestServerFallsBackToGrabAndOpen drives the EPick through rdk's gripper gRPC service, the same
// handler viam-server runs, to show SetPercentOpen lands on exactly Grab's and Open's writes.
func TestServerFallsBackToGrabAndOpen(t *testing.T) {
	ctx := context.Background()
	f := newFakeURCap(t)
	conn, err := net.Dial("tcp", f.ln.Addr().String())
	test.That(t, err, test.ShouldBeNil)
	name := gripper.Named("epick")
	g := &epickGripper{
		Named:    name.AsNamed(),
		conf:     &Config{},
		logger:   logging.NewTestLogger(t),
		opMgr:    operation.NewSingleOperationManager(),
		addr:     f.ln.Addr().String(),
		requests: make(chan socketRequest),
		quit:     make(chan struct{}),
		done:     make(chan struct{}),
	}
	go g.ioLoop(conn)
	defer func() {
		test.That(t, g.Close(ctx), test.ShouldBeNil)
		f.close()
	}()

	coll, err := resource.NewAPIResourceCollection(gripper.API, map[resource.Name]gripper.Gripper{name: g})
	test.That(t, err, test.ShouldBeNil)
	srv := gripper.NewRPCServiceServer(coll, logging.NewTestLogger(t)).(pb.GripperServiceServer)

	props, err := srv.GetProperties(ctx, &pb.GetPropertiesRequest{Name: name.ShortName()})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, props.PercentOpenSupported, test.ShouldBeFalse)

	_, err = g.Grab(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	grabWrites := f.takeWrites()
	test.That(t, g.Open(ctx, nil), test.ShouldBeNil)
	openWrites := f.takeWrites()
	test.That(t, grabWrites, test.ShouldResemble, []string{"ACT 1", "GTO 0", "MOD 1", "POS 0", "SPE 0", "FOR 90", "GTO 1"})
	test.That(t, openWrites, test.ShouldResemble, []string{"ACT 1", "GTO 0", "POS 100", "GTO 1"})

	_, err = srv.SetPercentOpen(ctx, &pb.SetPercentOpenRequest{Name: name.ShortName(), PercentOpen: 0.2})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, f.takeWrites(), test.ShouldResemble, grabWrites)

	_, err = srv.SetPercentOpen(ctx, &pb.SetPercentOpenRequest{Name: name.ShortName(), PercentOpen: 0.8})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, f.takeWrites(), test.ShouldResemble, openWrites)

	_, err = srv.GetPercentOpen(ctx, &pb.GetPercentOpenRequest{Name: name.ShortName()})
	test.That(t, rdkgrpc.IsUnimplementedError(err), test.ShouldBeTrue)
}
