package handeye

import (
	"context"
	"errors"
	"math"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/arm/kinematics"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/testutils/inject"
	"go.viam.com/test"
)

func ur5eReady(j0 float64) []referenceframe.Input {
	return []referenceframe.Input{referenceframe.Input(j0), -math.Pi / 2, math.Pi / 2, -math.Pi / 2, -math.Pi / 2, 0}
}

// Sits where the wrist passes when the base swings from 0 to π with the other joints held.
func midSwingObstacle(t *testing.T) spatialmath.Geometry {
	t.Helper()
	box, err := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{X: 100, Y: -440, Z: 560}), r3.Vector{X: 200, Y: 200, Z: 200}, "obstacle")
	test.That(t, err, test.ShouldBeNil)
	return box
}

// returnCell is world → arm (UR5e) parked at current, plus a world-frame obstacle when one is given.
func returnCell(t *testing.T, current []referenceframe.Input, obstacle spatialmath.Geometry) (*handeye, *referenceframe.SimpleModel, *[][][]referenceframe.Input) {
	t.Helper()
	model, err := kinematics.ModelFromName(kinematics.UR5e, "arm")
	test.That(t, err, test.ShouldBeNil)
	armModel := model.(*referenceframe.SimpleModel)

	parts := []*referenceframe.FrameSystemPart{
		{FrameConfig: referenceframe.NewLinkInFrame(referenceframe.World, spatialmath.NewZeroPose(), "arm", nil), ModelFrame: armModel},
	}
	if obstacle != nil {
		parts = append(parts, &referenceframe.FrameSystemPart{
			FrameConfig: referenceframe.NewLinkInFrame(referenceframe.World, spatialmath.NewZeroPose(), "obstacle", obstacle),
		})
	}
	fsSvc := inject.NewFrameSystemService("test")
	fsSvc.FrameSystemConfigFunc = func(_ context.Context) (*framesystem.Config, error) {
		return &framesystem.Config{Parts: parts}, nil
	}
	fsSvc.CurrentInputsFunc = func(_ context.Context) (referenceframe.FrameSystemInputs, error) {
		return referenceframe.FrameSystemInputs{"arm": current}, nil
	}

	var moves [][][]referenceframe.Input
	a := inject.NewArm("arm")
	a.MoveThroughJointPositionsFunc = func(_ context.Context, positions [][]referenceframe.Input, _ *arm.MoveOptions, _ map[string]interface{}) error {
		moves = append(moves, positions)
		return nil
	}
	return &handeye{
		logger:    logging.NewTestLogger(t),
		cfg:       &Config{SaveSlowPlanThresholdMs: math.MaxInt32},
		arm:       a,
		fsService: fsSvc,
	}, armModel, &moves
}

// pathHits reports whether joint interpolation from start through waypoints puts any arm link into obstacle.
func pathHits(t *testing.T, model *referenceframe.SimpleModel, start []referenceframe.Input, waypoints [][]referenceframe.Input, obstacle spatialmath.Geometry) bool {
	t.Helper()
	const steps = 200
	from := start
	for _, to := range waypoints {
		for i := 0; i <= steps; i++ {
			in, err := model.Interpolate(from, to, float64(i)/steps)
			test.That(t, err, test.ShouldBeNil)
			gif, err := model.Geometries(in)
			test.That(t, err, test.ShouldBeNil)
			for _, g := range gif.Geometries() {
				hit, _, err := g.CollidesWith(obstacle, 0)
				test.That(t, err, test.ShouldBeNil)
				if hit {
					return true
				}
			}
		}
		from = to
	}
	return false
}

func TestReturnToStartingPoseSkippedWhenCancelled(t *testing.T) {
	h, _, moves := returnCell(t, ur5eReady(0), nil)
	cancelled, cancel := context.WithCancel(context.Background())
	cancel()
	h.returnToStartingPose(cancelled, ur5eReady(math.Pi), "test")
	test.That(t, *moves, test.ShouldBeEmpty)
}

func TestReturnToStartingPoseMovesToJointsWhenPathIsClear(t *testing.T) {
	h, _, moves := returnCell(t, ur5eReady(0), nil)
	starting := ur5eReady(math.Pi)
	h.returnToStartingPose(context.Background(), starting, "test")
	test.That(t, len(*moves), test.ShouldEqual, 1)
	traj := (*moves)[0]
	test.That(t, traj[len(traj)-1], test.ShouldResemble, starting)
}

func TestReturnToStartingPosePlansAroundObstacleOnDirectPath(t *testing.T) {
	current, starting := ur5eReady(0), ur5eReady(math.Pi)
	obstacle := midSwingObstacle(t)
	h, model, moves := returnCell(t, current, obstacle)
	test.That(t, pathHits(t, model, current, [][]referenceframe.Input{starting}, obstacle), test.ShouldBeTrue)

	h.returnToStartingPose(context.Background(), starting, "test")
	test.That(t, len(*moves), test.ShouldEqual, 1)
	traj := (*moves)[0]
	test.That(t, len(traj), test.ShouldBeGreaterThan, 1)
	test.That(t, traj[len(traj)-1], test.ShouldResemble, starting)
	test.That(t, pathHits(t, model, current, traj, obstacle), test.ShouldBeFalse)
}

func TestReturnToStartingPoseStaysPutWhenStartIsBlocked(t *testing.T) {
	starting := ur5eReady(math.Pi)
	model, err := kinematics.ModelFromName(kinematics.UR5e, "arm")
	test.That(t, err, test.ShouldBeNil)
	ee, err := model.Transform(starting)
	test.That(t, err, test.ShouldBeNil)
	onStart, err := spatialmath.NewBox(spatialmath.NewPoseFromPoint(ee.Point()), r3.Vector{X: 100, Y: 100, Z: 100}, "obstacle")
	test.That(t, err, test.ShouldBeNil)

	h, _, moves := returnCell(t, ur5eReady(0), onStart)
	h.returnToStartingPose(context.Background(), starting, "test")
	test.That(t, *moves, test.ShouldBeEmpty)
}

func TestReturnToStartingPoseStaysPutWhenFrameSystemFails(t *testing.T) {
	h, _, moves := returnCell(t, ur5eReady(0), nil)
	h.fsService.(*inject.FrameSystemService).FrameSystemConfigFunc = func(_ context.Context) (*framesystem.Config, error) {
		return nil, errors.New("boom")
	}
	h.returnToStartingPose(context.Background(), ur5eReady(math.Pi), "test")
	test.That(t, *moves, test.ShouldBeEmpty)
}

func TestReturnToStartingPoseHoldsFrozenGantry(t *testing.T) {
	h, executed := gantryCell(t, 1000)
	starting := ur5eReady(math.Pi / 2)
	h.returnToStartingPose(context.Background(), starting, "test")
	test.That(t, *executed, test.ShouldNotBeEmpty)
	test.That(t, (*executed)[len(*executed)-1], test.ShouldResemble, starting)
}
