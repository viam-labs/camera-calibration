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

func TestBuildFrameSystemUsesService(t *testing.T) {
	fsSvc := inject.NewFrameSystemService("test")
	fsSvc.FrameSystemConfigFunc = func(_ context.Context) (*framesystem.Config, error) {
		return &framesystem.Config{Parts: nil}, nil
	}
	fsSvc.CurrentInputsFunc = func(_ context.Context) (referenceframe.FrameSystemInputs, error) {
		return referenceframe.FrameSystemInputs{}, nil
	}
	h := &handeye{
		logger:    logging.NewTestLogger(t),
		cfg:       &Config{},
		arm:       inject.NewArm("arm"),
		fsService: fsSvc,
	}
	fs, err := h.buildFrameSystem(context.Background())
	test.That(t, err, test.ShouldBeNil)
	test.That(t, fs, test.ShouldNotBeNil)
}

func TestBuildFrameSystemPropagatesServiceError(t *testing.T) {
	fsSvc := inject.NewFrameSystemService("test")
	fsSvc.FrameSystemConfigFunc = func(_ context.Context) (*framesystem.Config, error) {
		return nil, errors.New("boom")
	}
	h := &handeye{
		logger:    logging.NewTestLogger(t),
		cfg:       &Config{},
		fsService: fsSvc,
	}
	_, err := h.buildFrameSystem(context.Background())
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "build frame system")
	test.That(t, err.Error(), test.ShouldContainSubstring, "boom")
}

func TestBuildFrameSystemAppliesInputRangeOverride(t *testing.T) {
	fsSvc := inject.NewFrameSystemService("test")
	fsSvc.FrameSystemConfigFunc = func(_ context.Context) (*framesystem.Config, error) {
		return &framesystem.Config{Parts: nil}, nil
	}
	h := &handeye{
		logger: logging.NewTestLogger(t),
		cfg: &Config{
			InputRangeOverride: map[string]referenceframe.Limit{
				"0": {Min: -1, Max: 1},
			},
		},
		arm:       armWithModel(makeTestArmModel(t), "nonexistent-arm"),
		fsService: fsSvc,
	}
	_, err := h.buildFrameSystem(context.Background())
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, "input_range_override")
}

const gantryTestGeomLabel = "rail"

// gantryCell is world → gantry-1 (prismatic +x, 0–3000 mm, at gantryX) → arm (UR5e).
func gantryCell(t *testing.T, gantryX float64) (*handeye, *[][]referenceframe.Input) {
	t.Helper()
	rail, err := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{X: 1500, Z: -100}), r3.Vector{X: 3200, Y: 200, Z: 50}, gantryTestGeomLabel)
	test.That(t, err, test.ShouldBeNil)
	slide, err := referenceframe.NewTranslationalFrameWithGeometry("slide", r3.Vector{X: 1}, referenceframe.Limit{Min: 0, Max: 3000}, rail)
	test.That(t, err, test.ShouldBeNil)
	gantryModel, err := referenceframe.NewSerialModel("gantry-1", []referenceframe.Frame{slide})
	test.That(t, err, test.ShouldBeNil)
	armModel, err := kinematics.ModelFromName(kinematics.UR5e, "arm")
	test.That(t, err, test.ShouldBeNil)

	fsSvc := inject.NewFrameSystemService("test")
	fsSvc.FrameSystemConfigFunc = func(_ context.Context) (*framesystem.Config, error) {
		return &framesystem.Config{Parts: []*referenceframe.FrameSystemPart{
			{FrameConfig: referenceframe.NewLinkInFrame(referenceframe.World, spatialmath.NewZeroPose(), "gantry-1", nil), ModelFrame: gantryModel},
			{FrameConfig: referenceframe.NewLinkInFrame("gantry-1", spatialmath.NewZeroPose(), "arm", nil), ModelFrame: armModel},
		}}, nil
	}
	fsSvc.CurrentInputsFunc = func(_ context.Context) (referenceframe.FrameSystemInputs, error) {
		return referenceframe.FrameSystemInputs{
			"gantry-1": {referenceframe.Input(gantryX)},
			"arm":      {0, -math.Pi / 2, math.Pi / 2, -math.Pi / 2, -math.Pi / 2, 0},
		}, nil
	}

	var executed [][]referenceframe.Input
	a := inject.NewArm("arm")
	a.MoveThroughJointPositionsFunc = func(_ context.Context, positions [][]referenceframe.Input, _ *arm.MoveOptions, _ map[string]interface{}) error {
		executed = positions
		return nil
	}
	return &handeye{
		logger:    logging.NewTestLogger(t),
		cfg:       &Config{SaveSlowPlanThresholdMs: math.MaxInt32, FrozenFrames: []string{"gantry-1"}},
		arm:       a,
		fsService: fsSvc,
	}, &executed
}

func TestPlanAndExecuteCannotUseGantryToReachTarget(t *testing.T) {
	h, executed := gantryCell(t, 0)
	fs, err := h.buildFrameSystem(context.Background())
	test.That(t, err, test.ShouldBeNil)

	outOfArmReach := spatialmath.NewPose(r3.Vector{X: 2000, Y: 300, Z: 300}, &spatialmath.OrientationVectorDegrees{OZ: -1})
	_, planErr, execErr := h.planAndExecute(context.Background(), fs, h.armPoseGoal(outOfArmReach), "test")
	test.That(t, execErr, test.ShouldBeNil)
	test.That(t, planErr, test.ShouldNotBeNil)
	test.That(t, planErr.Error(), test.ShouldContainSubstring, "too far")
	test.That(t, *executed, test.ShouldBeNil)
}

func TestPlanAndExecuteReachesTargetWithGantryFixed(t *testing.T) {
	h, executed := gantryCell(t, 0)
	fs, err := h.buildFrameSystem(context.Background())
	test.That(t, err, test.ShouldBeNil)

	target := spatialmath.NewPose(r3.Vector{X: 400, Y: 300, Z: 300}, &spatialmath.OrientationVectorDegrees{OZ: -1})
	_, planErr, execErr := h.planAndExecute(context.Background(), fs, h.armPoseGoal(target), "test")
	test.That(t, planErr, test.ShouldBeNil)
	test.That(t, execErr, test.ShouldBeNil)
	test.That(t, *executed, test.ShouldNotBeEmpty)

	// Re-check the endpoint against the unfrozen system at the gantry's real position.
	raw, err := framesystem.NewFromService(context.Background(), h.fsService, nil)
	test.That(t, err, test.ShouldBeNil)
	final := (*executed)[len(*executed)-1]
	inputs := referenceframe.FrameSystemInputs{"gantry-1": {0}, "arm": final}.ToLinearInputs()
	got, err := raw.Transform(inputs, referenceframe.NewPoseInFrame("arm", spatialmath.NewZeroPose()), referenceframe.World)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, spatialmath.PoseAlmostCoincidentEps(got.(*referenceframe.PoseInFrame).Pose(), target, 1), test.ShouldBeTrue)
}

func TestPlanAndExecuteHoldsGantryAtNonZeroSlide(t *testing.T) {
	h, executed := gantryCell(t, 1000)
	fs, err := h.buildFrameSystem(context.Background())
	test.That(t, err, test.ShouldBeNil)

	target := spatialmath.NewPose(r3.Vector{X: 1400, Y: 300, Z: 300}, &spatialmath.OrientationVectorDegrees{OZ: -1})
	_, planErr, execErr := h.planAndExecute(context.Background(), fs, h.armPoseGoal(target), "test")
	test.That(t, planErr, test.ShouldBeNil)
	test.That(t, execErr, test.ShouldBeNil)
	test.That(t, *executed, test.ShouldNotBeEmpty)

	final := (*executed)[len(*executed)-1]
	inputs := referenceframe.FrameSystemInputs{"gantry-1": {1000}, "arm": final}.ToLinearInputs()
	got, err := fs.Transform(inputs, referenceframe.NewPoseInFrame("arm", spatialmath.NewZeroPose()), referenceframe.World)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, spatialmath.PoseAlmostCoincidentEps(got.(*referenceframe.PoseInFrame).Pose(), target, 1), test.ShouldBeTrue)
}

func TestBuildFrameSystemRejectsUnknownFrozenFrame(t *testing.T) {
	h, _ := gantryCell(t, 0)
	h.cfg.FrozenFrames = []string{"nope"}
	_, err := h.buildFrameSystem(context.Background())
	test.That(t, err, test.ShouldNotBeNil)
	test.That(t, err.Error(), test.ShouldContainSubstring, `frozen_frames entry "nope"`)
}

func TestPlanAndExecuteRejectsPlanThatMovesNonArmFrame(t *testing.T) {
	h, executed := gantryCell(t, 0)
	h.cfg.FrozenFrames = nil
	unfrozen, err := h.buildFrameSystem(context.Background())
	test.That(t, err, test.ShouldBeNil)

	outOfArmReach := spatialmath.NewPose(r3.Vector{X: 2000, Y: 300, Z: 300}, &spatialmath.OrientationVectorDegrees{OZ: -1})
	_, planErr, execErr := h.planAndExecute(context.Background(), unfrozen, h.armPoseGoal(outOfArmReach), "test")
	test.That(t, planErr, test.ShouldBeNil)
	test.That(t, execErr, test.ShouldNotBeNil)
	test.That(t, execErr.Error(), test.ShouldContainSubstring, `plan moves frame "gantry-1"`)
	test.That(t, *executed, test.ShouldBeNil)
}
