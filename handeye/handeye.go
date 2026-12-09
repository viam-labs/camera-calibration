// Package handeye implements a Viam service for hand-eye calibration.
// Supports eye-in-hand (camera on arm, board in world) and eye-to-hand
// (camera static, board on arm).
package handeye

import (
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"math"
	"math/rand"
	"os"
	"path/filepath"
	"slices"
	"strconv"
	"sync"
	"sync/atomic"
	"time"

	"github.com/erh/vmodutils/file_utils"
	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/posetracker"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/motionplan"
	"go.viam.com/rdk/motionplan/armplanning"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/services/generic"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/utils"

	"github.com/viam-labs/camera-calibration/internal/fileio"
	"github.com/viam-labs/camera-calibration/internal/verb"
	"github.com/viam-labs/camera-calibration/pyrunner"
)

// Model is the eye-in-hand calibration service.
var Model = resource.NewModel("viam", "camera-calibration", "eye_in_hand")

// ModelEyeToHand is the eye-to-hand calibration service.
var ModelEyeToHand = resource.NewModel("viam", "camera-calibration", "eye_to_hand")

// DeprecatedModel is the former name for Model; kept as an alias that logs a
// warning so existing configs don't break. Remove once no machine references it.
var DeprecatedModel = resource.NewModel("viam", "camera-calibration", "handeye")

const (
	modeEyeInHand = "eye_in_hand"
	modeEyeToHand = "eye_to_hand"
)

func init() {
	resource.RegisterService(generic.API, Model,
		resource.Registration[resource.Resource, *Config]{
			Constructor: newEyeInHand,
		},
	)
	resource.RegisterService(generic.API, ModelEyeToHand,
		resource.Registration[resource.Resource, *Config]{
			Constructor: newEyeToHand,
		},
	)
	resource.RegisterService(generic.API, DeprecatedModel,
		resource.Registration[resource.Resource, *Config]{
			Constructor: newHandeyeDeprecated,
		},
	)
}

func newEyeInHand(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (resource.Resource, error) {
	return newHandeye(ctx, deps, conf, logger, modeEyeInHand)
}

func newEyeToHand(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (resource.Resource, error) {
	return newHandeye(ctx, deps, conf, logger, modeEyeToHand)
}

func newHandeyeDeprecated(ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger) (resource.Resource, error) {
	logger.Warn("viam:camera-calibration:handeye is deprecated — rename to viam:camera-calibration:eye_in_hand in your machine config. The handeye alias will be removed in a future release.")
	return newEyeInHand(ctx, deps, conf, logger)
}

// Config is the handeye service configuration.
type Config struct {
	Arm                     string                          `json:"arm"`
	PoseTracker             string                          `json:"pose_tracker"`
	WorkspaceBounds         WorkspaceBounds                 `json:"workspace_bounds"`
	SettleSeconds           float64                         `json:"settle_seconds"`
	InputRangeOverride      map[string]referenceframe.Limit `json:"input_range_override,omitempty"`
	AutoApplyResult         *bool                           `json:"auto_apply_result,omitempty"`
	TargetCamera            string                          `json:"target_camera,omitempty"`
	Quality                 QualityGates                    `json:"quality,omitempty"`
	MaxConsecutiveFailures  int                             `json:"max_consecutive_failures,omitempty"`
	SaveSlowPlanThresholdMs int                             `json:"save_slow_plan_threshold_ms,omitempty"`
	SaveAllPlans            bool                            `json:"save_all_plans,omitempty"`
	SaveCaptureImages       bool                            `json:"save_capture_images,omitempty"`
	MinPosesForEarlyStop    int                             `json:"min_poses_for_early_stop,omitempty"`
	MaxPoses                int                             `json:"max_poses,omitempty"`
	// AllowedCollisionObstacles names frames the arm is permitted to collide with
	// during the sweep. Each name must match a frame already in the machine's frame
	// system (typically an obstacle component). Lets operators keep workcell
	// obstacles configured for normal operation while still running calibration.
	AllowedCollisionObstacles []string `json:"allowed_collision_obstacles,omitempty"`
	// FrozenFrames names movable frames (e.g. a gantry the arm rides on) that motion planning
	// must hold at their current inputs, since only the arm is commanded during the sweep.
	FrozenFrames []string `json:"frozen_frames,omitempty"`
}

// QualityGates are the thresholds the solve result must clear for auto-apply.
// Field names mirror the metric fields emitted in the DoCommand result's `quality` block.
type QualityGates struct {
	MaxTranslationResidualMM     float64 `json:"max_translation_residual_mm,omitempty"`
	MaxRotationResidualDeg       float64 `json:"max_rotation_residual_deg,omitempty"`
	MinPoseDiversityDeg          float64 `json:"min_pose_diversity_deg,omitempty"`
	MaxMeanStationReprojectionPx float64 `json:"max_mean_station_reprojection_px,omitempty"`
	// 0 disables the gate (opt-in).
	MaxStationReprojectionPx float64 `json:"max_station_reprojection_px,omitempty"`
}

func (cfg *Config) autoApplyEnabled() bool {
	return cfg.AutoApplyResult == nil || *cfg.AutoApplyResult
}

// Validate returns implicit dependencies and any config errors.
func (cfg *Config) Validate(path string) ([]string, []string, error) {
	if cfg.Arm == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "arm")
	}
	if cfg.PoseTracker == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "pose_tracker")
	}
	if !cfg.WorkspaceBounds.IsZero() {
		if err := validateWorkspaceBounds(cfg.WorkspaceBounds); err != nil {
			return nil, nil, err
		}
	}
	if cfg.SettleSeconds < 0 {
		return nil, nil, fmt.Errorf("settle_seconds must be >= 0 (0 uses the default), got %g", cfg.SettleSeconds)
	}
	if cfg.Quality.MaxTranslationResidualMM < 0 {
		return nil, nil, fmt.Errorf("quality.max_translation_residual_mm must be >= 0 (0 uses the default), got %g", cfg.Quality.MaxTranslationResidualMM)
	}
	if cfg.Quality.MaxRotationResidualDeg < 0 {
		return nil, nil, fmt.Errorf("quality.max_rotation_residual_deg must be >= 0 (0 uses the default), got %g", cfg.Quality.MaxRotationResidualDeg)
	}
	if cfg.Quality.MinPoseDiversityDeg < 0 {
		return nil, nil, fmt.Errorf("quality.min_pose_diversity_deg must be >= 0 (0 uses the default), got %g", cfg.Quality.MinPoseDiversityDeg)
	}
	if cfg.Quality.MaxMeanStationReprojectionPx < 0 {
		return nil, nil, fmt.Errorf("quality.max_mean_station_reprojection_px must be >= 0 (0 uses the default), got %g", cfg.Quality.MaxMeanStationReprojectionPx)
	}
	if cfg.Quality.MaxStationReprojectionPx < 0 {
		return nil, nil, fmt.Errorf("quality.max_station_reprojection_px must be >= 0 (0 disables the gate), got %g", cfg.Quality.MaxStationReprojectionPx)
	}
	if cfg.MaxConsecutiveFailures < 0 {
		return nil, nil, fmt.Errorf("max_consecutive_failures must be >= 0 (0 uses the default), got %d", cfg.MaxConsecutiveFailures)
	}
	if cfg.SaveSlowPlanThresholdMs < 0 {
		return nil, nil, fmt.Errorf("save_slow_plan_threshold_ms must be >= 0 (0 uses the default), got %d", cfg.SaveSlowPlanThresholdMs)
	}
	if cfg.MinPosesForEarlyStop < 0 {
		return nil, nil, fmt.Errorf("min_poses_for_early_stop must be >= 0 (0 uses the default), got %d", cfg.MinPosesForEarlyStop)
	}
	if cfg.MaxPoses < 0 {
		return nil, nil, fmt.Errorf("max_poses must be >= 0 (0 uses the default), got %d", cfg.MaxPoses)
	}
	if cfg.MaxPoses > 0 && cfg.MinPosesForEarlyStop > cfg.MaxPoses {
		return nil, nil, fmt.Errorf("min_poses_for_early_stop (%d) must be <= max_poses (%d)", cfg.MinPosesForEarlyStop, cfg.MaxPoses)
	}
	for i, name := range cfg.AllowedCollisionObstacles {
		if name == "" {
			return nil, nil, fmt.Errorf("allowed_collision_obstacles[%d] is empty; remove the entry or set an obstacle frame name", i)
		}
	}
	for i, name := range cfg.FrozenFrames {
		if name == "" {
			return nil, nil, fmt.Errorf("frozen_frames[%d] is empty; remove the entry or set a movable frame name", i)
		}
		if name == cfg.Arm {
			return nil, nil, fmt.Errorf("frozen_frames[%d] is the arm %q, which calibration must move", i, name)
		}
	}
	return []string{cfg.Arm, cfg.PoseTracker}, nil, nil
}

const (
	defaultMaxTranslationResidualMM     = 5.0
	defaultMaxRotationResidualDeg       = 2.0
	defaultMinPoseDiversityDeg          = 30.0
	defaultMaxMeanStationReprojectionPx = 2.0
	defaultMaxConsecutiveFailures       = 200
	defaultSaveSlowPlanThresholdMs      = 1500
	defaultMinPosesForEarlyStop         = 15
	defaultMaxPoses                     = 40
)

type handeye struct {
	resource.AlwaysRebuild

	name        resource.Name
	logger      logging.Logger
	cfg         *Config
	mode        string
	arm         arm.Arm
	tracker     posetracker.PoseTracker
	fsService   framesystem.Service
	fileSaver   *fileio.FileSaver
	pythonBin   string
	solvePath   string
	persistPath string

	mu         sync.Mutex
	lastResult map[string]interface{}
	progress   progressState

	worker        *utils.StoppableWorkers
	workerRunning atomic.Bool
}

func (h *handeye) isEyeToHand() bool { return h.mode == modeEyeToHand }

type progressState struct {
	state              string
	positionsCaptured  int
	positionsAttempted int
	startedAt          time.Time
	completedAt        time.Time
	lastError          string
	lastQuality        map[string]interface{}
}

func newHandeye(
	_ context.Context,
	deps resource.Dependencies,
	conf resource.Config,
	logger logging.Logger,
	mode string,
) (resource.Resource, error) {
	cfg, err := resource.NativeConfig[*Config](conf)
	if err != nil {
		return nil, err
	}
	if cfg.SettleSeconds == 0 {
		cfg.SettleSeconds = 2.0
	}
	if cfg.Quality.MaxTranslationResidualMM == 0 {
		cfg.Quality.MaxTranslationResidualMM = defaultMaxTranslationResidualMM
	}
	if cfg.Quality.MaxRotationResidualDeg == 0 {
		cfg.Quality.MaxRotationResidualDeg = defaultMaxRotationResidualDeg
	}
	if cfg.Quality.MinPoseDiversityDeg == 0 {
		cfg.Quality.MinPoseDiversityDeg = defaultMinPoseDiversityDeg
	}
	if cfg.Quality.MaxMeanStationReprojectionPx == 0 {
		cfg.Quality.MaxMeanStationReprojectionPx = defaultMaxMeanStationReprojectionPx
	}
	if cfg.MaxConsecutiveFailures == 0 {
		cfg.MaxConsecutiveFailures = defaultMaxConsecutiveFailures
	}
	if cfg.SaveSlowPlanThresholdMs == 0 {
		cfg.SaveSlowPlanThresholdMs = defaultSaveSlowPlanThresholdMs
	}
	if cfg.MinPosesForEarlyStop == 0 {
		cfg.MinPosesForEarlyStop = defaultMinPosesForEarlyStop
	}
	if cfg.MaxPoses == 0 {
		cfg.MaxPoses = defaultMaxPoses
	}
	a, err := arm.FromProvider(deps, cfg.Arm)
	if err != nil {
		return nil, fmt.Errorf("handeye: get arm dep %q: %w", cfg.Arm, err)
	}
	tr, err := posetracker.FromProvider(deps, cfg.PoseTracker)
	if err != nil {
		return nil, fmt.Errorf("handeye: get pose_tracker dep %q: %w", cfg.PoseTracker, err)
	}
	fsService, err := framesystem.FromDependencies(deps)
	if err != nil {
		return nil, fmt.Errorf("handeye: get framesystem service: %w", err)
	}
	exePath, err := os.Executable()
	if err != nil {
		return nil, fmt.Errorf("handeye: resolve executable path: %w", err)
	}
	moduleRoot := filepath.Dir(filepath.Dir(exePath))
	name := conf.ResourceName()
	h := &handeye{
		name:        name,
		logger:      logger,
		progress:    progressState{state: "ready"},
		cfg:         cfg,
		mode:        mode,
		arm:         a,
		tracker:     tr,
		fsService:   fsService,
		fileSaver:   fileio.NewFileSaver(logger),
		pythonBin:   filepath.Join(moduleRoot, ".venv", "bin", "python"),
		solvePath:   filepath.Join(moduleRoot, "python", "solve.py"),
		persistPath: persistFilePath(name.Name),
		worker:      utils.NewBackgroundStoppableWorkers(),
	}
	h.loadLastResult()
	return h, nil
}

func (h *handeye) Close(_ context.Context) error {
	h.worker.Stop()
	return h.fileSaver.Close()
}

func (h *handeye) Name() resource.Name {
	return h.name
}

func (h *handeye) DoCommand(
	ctx context.Context,
	cmd map[string]interface{},
) (map[string]interface{}, error) {
	v, err := verb.Single(cmd)
	if err != nil {
		return nil, err
	}
	switch v {
	case "calibrate":
		return h.calibrate(ctx)
	case "cancel":
		return h.cancel(ctx)
	case "status":
		return h.Status(ctx)
	default:
		return nil, fmt.Errorf("unknown verb %q; expected calibrate, cancel, or status", v)
	}
}

func (h *handeye) calibrate(_ context.Context) (map[string]interface{}, error) {
	if h.workerRunning.Load() {
		return nil, errors.New("handeye: calibrate already running")
	}

	h.mu.Lock()
	h.progress = progressState{state: "capturing", startedAt: time.Now()}
	h.lastResult = nil
	h.mu.Unlock()
	h.deletePersistedResult()

	h.workerRunning.Store(true)
	h.worker.Add(func(workerCtx context.Context) {
		// Escape the 10-min default gRPC timeout the RDK server interceptor
		// stamps onto every unary call (rdk/grpc/interceptors.go). A hand-eye
		// sweep can legitimately run longer than 10 min and would otherwise
		// die mid-flight.
		timeoutCtx, cancel := context.WithTimeout(workerCtx, time.Hour*24)
		defer cancel()
		defer h.workerRunning.Store(false)
		h.runCalibration(timeoutCtx)
	})

	return map[string]interface{}{"started": true, "state": "capturing"}, nil
}

func (h *handeye) runCalibration(ctx context.Context) {
	fail := func(err error) {
		h.mu.Lock()
		// Don't overwrite a state the cancel verb already set to "cancelled".
		if h.progress.state != "cancelled" {
			h.progress.state = "failed"
			h.progress.completedAt = time.Now()
			h.progress.lastError = err.Error()
		}
		h.mu.Unlock()
		h.logger.Error(err.Error())
	}

	if h.cfg.autoApplyEnabled() {
		if err := h.verifyCameraFrameParent(ctx); err != nil {
			fail(fmt.Errorf("handeye: %w", err))
			return
		}
	}

	startingJoints, err := h.arm.JointPositions(ctx, nil)
	if err != nil {
		fail(fmt.Errorf("handeye: read starting joints: %w", err))
		return
	}
	if cerr := h.checkStartingJointsInBounds(ctx, startingJoints); cerr != nil {
		fail(cerr)
		return
	}
	passID := fmt.Sprintf("camera-calibration-%d", time.Now().Unix())
	defer h.returnToStartingPose(ctx, startingJoints, passID)

	seedRes, err := h.seed(ctx)
	if err != nil {
		fail(fmt.Errorf("handeye: seed: %w", err))
		return
	}

	visParams, err := h.fetchVisibilityParams(ctx)
	if err != nil {
		h.logger.Warnf("handeye: skipping visibility pre-filter: %v", err)
	}
	// OpenCV's board frame origin is the top-left chessboard corner, not the center;
	// shift so sampleCenter / boardInArm anchor on the actual middle of the board.
	var boardOriginToCenter spatialmath.Pose
	if visParams != nil {
		boardOriginToCenter = spatialmath.NewPoseFromPoint(r3.Vector{X: visParams.halfW, Y: visParams.halfH})
	}
	sampleCenter := seedRes.SampleCenter
	lookAt := seedRes.LookAtPoint
	if boardOriginToCenter != nil && !h.isEyeToHand() {
		sampleCenter = spatialmath.Compose(sampleCenter, boardOriginToCenter)
		lookAt = sampleCenter.Point()
	}
	boardInArm := seedRes.BoardInArm
	if boardOriginToCenter != nil && h.isEyeToHand() {
		boardInArm = spatialmath.Compose(boardInArm, boardOriginToCenter)
	}

	centerPt := sampleCenter.Point()
	centerRvec := sampleCenter.Orientation().AxisAngles().ToR3()
	h.logger.Infof("handeye: seed sample_center=(%.1f, %.1f, %.1f) rvec=(%.3f, %.3f, %.3f) look_at=(%.1f, %.1f, %.1f)",
		centerPt.X, centerPt.Y, centerPt.Z, centerRvec.X, centerRvec.Y, centerRvec.Z,
		lookAt.X, lookAt.Y, lookAt.Z)

	var bounds AbsoluteBounds
	if h.cfg.WorkspaceBounds.IsZero() {
		if h.isEyeToHand() {
			bounds = deriveDefaultBoundsSymmetric(centerPt)
		} else {
			bounds = deriveDefaultBounds(centerPt)
		}
		h.logger.Infof("handeye: auto-derived workspace_bounds x=[%.1f, %.1f] y=[%.1f, %.1f] z=[%.1f, %.1f]",
			bounds.X.Min, bounds.X.Max, bounds.Y.Min, bounds.Y.Max, bounds.Z.Min, bounds.Z.Max)
	} else {
		bounds = h.cfg.WorkspaceBounds.Resolve(centerPt)
		if h.cfg.WorkspaceBounds.Mode == WorkspaceBoundsModeRelativeToBoard {
			h.logger.Infof("handeye: resolved relative_to_board workspace_bounds x=[%.1f, %.1f] y=[%.1f, %.1f] z=[%.1f, %.1f]",
				bounds.X.Min, bounds.X.Max, bounds.Y.Min, bounds.Y.Max, bounds.Z.Min, bounds.Z.Max)
		}
	}

	//nolint:gosec // sampling for pose generation, not crypto
	rng := rand.New(rand.NewSource(time.Now().UnixNano()))
	forwardInTarget := seedRes.ForwardInTarget

	var fixedBoardInWorld, fixedCameraInWorld spatialmath.Pose
	var frameOffset spatialmath.Pose
	if h.isEyeToHand() {
		fixedCameraInWorld = seedRes.CameraInWorldEst
		frameOffset = boardInArm
	} else {
		fixedBoardInWorld = sampleCenter
		frameOffset = seedRes.CameraInArm
	}
	frameOffsetInv := spatialmath.PoseInverse(frameOffset)

	// generatePose returns a camera/board target in world; back-solve to the arm-end goal.
	toArmEnd := func(target spatialmath.Pose) spatialmath.Pose {
		return spatialmath.Compose(target, frameOffsetInv)
	}

	const maxVisTries = 50
	var prefilterRejections int
	generateFiltered := func() spatialmath.Pose {
		for i := 0; i < maxVisTries; i++ {
			target := generatePose(lookAt, bounds, rng, forwardInTarget)
			if visParams == nil {
				return toArmEnd(target)
			}
			boardInWorld := fixedBoardInWorld
			cameraInWorld := fixedCameraInWorld
			if h.isEyeToHand() {
				boardInWorld = target
			} else {
				cameraInWorld = target
			}
			if visParams.boardVisibleAt(boardInWorld, cameraInWorld) {
				return toArmEnd(target)
			}
			prefilterRejections++
		}
		return toArmEnd(generatePose(lookAt, bounds, rng, forwardInTarget))
	}

	pool := &posePool{}
	for pool.len() < h.cfg.MaxPoses {
		pool.add(generateFiltered())
	}
	const poolRefillThreshold = 5
	var captured []spatialmath.Pose
	nextPose := func() (spatialmath.Pose, error) {
		if pool.len() < poolRefillThreshold {
			for i := 0; i < h.cfg.MaxPoses/2; i++ {
				pool.add(generateFiltered())
			}
		}
		current, cerr := h.arm.EndPosition(ctx, nil)
		if cerr != nil {
			return nil, fmt.Errorf("read arm end position: %w", cerr)
		}
		return pool.popBest(current, captured), nil
	}
	onCaptured := func(p spatialmath.Pose) { captured = append(captured, p) }

	var earlyStopResult map[string]interface{}
	shouldStop := func(stations []map[string]interface{}) bool {
		if len(stations) < h.cfg.MinPosesForEarlyStop {
			return false
		}
		result, serr := h.runSolver(ctx, stations)
		if serr != nil {
			return false
		}
		quality, qerr := qualityFromResult(result)
		if qerr != nil {
			return false
		}
		failedGates, gerr := h.evaluateQualityGates(quality)
		if gerr != nil {
			return false
		}
		stampQualityStatus(quality, failedGates)
		h.mu.Lock()
		h.progress.lastQuality = quality
		h.mu.Unlock()
		if len(failedGates) > 0 {
			return false
		}
		earlyStopResult = result
		return true
	}

	stations, err := h.sweepAndCapture(ctx, passID, h.cfg.MaxPoses, nextPose, onCaptured, shouldStop)
	if visParams != nil {
		h.logger.Infof("handeye: visibility pre-filter rejected %d candidate poses before planning", prefilterRejections)
	}
	if err != nil {
		fail(fmt.Errorf("handeye: sweep: %w", err))
		return
	}

	h.mu.Lock()
	h.progress.state = "solving"
	h.mu.Unlock()

	result := earlyStopResult
	if result == nil {
		result, err = h.runSolver(ctx, stations)
		if err != nil {
			fail(err)
			return
		}
	}

	quality, err := qualityFromResult(result)
	if err != nil {
		fail(fmt.Errorf("handeye: %w", err))
		return
	}
	failedGates, err := h.evaluateQualityGates(quality)
	if err != nil {
		fail(fmt.Errorf("handeye: evaluate quality gates: %w", err))
		return
	}
	stampQualityStatus(quality, failedGates)

	if h.cfg.autoApplyEnabled() {
		h.mu.Lock()
		h.progress.state = "applying"
		h.mu.Unlock()
		if len(failedGates) > 0 {
			result["auto_applied"] = false
		} else {
			if err := h.applyToConfig(ctx, result); err != nil {
				fail(fmt.Errorf("handeye: auto-apply: %w", err))
				return
			}
			result["auto_applied"] = true
		}
	}

	h.mu.Lock()
	h.lastResult = result
	h.progress.state = "complete"
	h.progress.completedAt = time.Now()
	h.mu.Unlock()
	h.saveLastResult()
}

type solveResponse struct {
	CameraInParentMM struct {
		Translation []float64 `json:"translation"`
		Rvec        []float64 `json:"rvec"`
	} `json:"camera_in_parent_mm"`
	Residuals struct {
		TranslationMM             float64 `json:"translation_mm"`
		RotationDeg               float64 `json:"rotation_deg"`
		PoseDiversityDeg          float64 `json:"pose_diversity_deg"`
		MeanStationReprojectionPx float64 `json:"mean_station_reprojection_px"`
		MaxStationReprojectionPx  float64 `json:"max_station_reprojection_px"`
	} `json:"residuals"`
}

func (s *solveResponse) toResult(parent string) map[string]interface{} {
	t := s.CameraInParentMM.Translation
	rvec := r3.Vector{X: s.CameraInParentMM.Rvec[0], Y: s.CameraInParentMM.Rvec[1], Z: s.CameraInParentMM.Rvec[2]}
	ovd := spatialmath.R3ToR4(rvec).OrientationVectorDegrees()
	return map[string]interface{}{
		"frame": map[string]interface{}{
			"parent":      parent,
			"translation": map[string]interface{}{"x": t[0], "y": t[1], "z": t[2]},
			"orientation": map[string]interface{}{
				"type": "ov_degrees",
				"value": map[string]interface{}{
					"x":  ovd.OX,
					"y":  ovd.OY,
					"z":  ovd.OZ,
					"th": ovd.Theta,
				},
			},
		},
		"quality": map[string]interface{}{
			"translation_residual_mm":      s.Residuals.TranslationMM,
			"rotation_residual_deg":        s.Residuals.RotationDeg,
			"pose_diversity_deg":           s.Residuals.PoseDiversityDeg,
			"mean_station_reprojection_px": s.Residuals.MeanStationReprojectionPx,
			"max_station_reprojection_px":  s.Residuals.MaxStationReprojectionPx,
		},
	}
}

func (h *handeye) runSolver(ctx context.Context, stations []map[string]interface{}) (map[string]interface{}, error) {
	payload, err := json.Marshal(map[string]interface{}{
		"stations":         stations,
		"method":           "tsai",
		"calibration_type": h.mode,
	})
	if err != nil {
		return nil, fmt.Errorf("handeye: marshal solve input: %w", err)
	}

	tmpFile, err := os.CreateTemp("", "handeye-solve-*.json")
	if err != nil {
		return nil, fmt.Errorf("handeye: create solve input temp file: %w", err)
	}
	defer func() { _ = os.Remove(tmpFile.Name()) }()
	if _, werr := tmpFile.Write(payload); werr != nil {
		_ = tmpFile.Close()
		return nil, fmt.Errorf("handeye: write solve input: %w", werr)
	}
	if cerr := tmpFile.Close(); cerr != nil {
		return nil, fmt.Errorf("handeye: close solve input: %w", cerr)
	}

	stdout, err := pyrunner.Run(ctx, h.logger, h.pythonBin, h.solvePath, tmpFile.Name())
	if err != nil {
		return nil, fmt.Errorf("handeye: solve: %w", err)
	}

	var resp solveResponse
	if err := json.Unmarshal(stdout, &resp); err != nil {
		return nil, fmt.Errorf("handeye: parse solve output: %w", err)
	}
	if len(resp.CameraInParentMM.Translation) != 3 || len(resp.CameraInParentMM.Rvec) != 3 {
		return nil, fmt.Errorf("handeye: solve output missing translation or rvec")
	}
	return resp.toResult(h.resultParent()), nil
}

func (h *handeye) resultParent() string {
	if h.isEyeToHand() {
		return h.cfg.Arm + "_origin"
	}
	return h.cfg.Arm
}

func (h *handeye) checkStartingJointsInBounds(ctx context.Context, joints []referenceframe.Input) error {
	if len(h.cfg.InputRangeOverride) == 0 {
		return nil
	}
	overrides := h.cfg.InputRangeOverride
	armModel, err := h.arm.Kinematics(ctx)
	if err != nil {
		return fmt.Errorf("handeye: get arm kinematics for pre-flight check: %w", err)
	}
	sm, ok := armModel.(*referenceframe.SimpleModel)
	if !ok {
		return nil
	}
	moveableNames := sm.MoveableFrameNames()
	for key, limit := range overrides {
		for i, name := range moveableNames {
			if key != name && key != strconv.Itoa(i) {
				continue
			}
			if i >= len(joints) {
				break
			}
			val := float64(joints[i])
			if val < limit.Min || val > limit.Max {
				return fmt.Errorf(
					"handeye: arm start position violates input_range_override: joint %q is at %.4f rad but must be within [%.4f, %.4f]. Move the arm to a valid position or widen input_range_override for this joint before running calibrate",
					name, val, limit.Min, limit.Max,
				)
			}
			break
		}
	}
	return nil
}

func (h *handeye) checkArmHealth(ctx context.Context, attempt int) error {
	if _, err := h.arm.JointPositions(ctx, nil); err != nil {
		return fmt.Errorf("handeye: attempt %d arm health check failed, halting sweep (arm may be in pstop, estop, or disconnected): %w", attempt, err)
	}
	return nil
}

func (h *handeye) returnToStartingPose(ctx context.Context, joints []referenceframe.Input, passID string) {
	if ctx.Err() != nil {
		return
	}
	fs, err := h.buildFrameSystem(ctx)
	if err != nil {
		h.logger.Errorf("handeye: not returning arm to starting pose, leaving it in place: %v", err)
		return
	}
	goal := armplanning.NewPlanState(nil, referenceframe.FrameSystemInputs{h.arm.Name().Name: joints})
	_, planErr, execErr := h.planAndExecute(ctx, fs, goal, passID)
	if planErr != nil {
		h.logger.Errorf("handeye: no collision-free path back to starting pose, leaving arm in place: %v", planErr)
		return
	}
	if execErr != nil {
		h.logger.Errorf("handeye: failed to return arm to starting pose: %v", execErr)
		return
	}
	h.logger.Info("handeye: returned arm to starting pose")
}

func (h *handeye) cancel(ctx context.Context) (map[string]interface{}, error) {
	if !h.workerRunning.Load() {
		return map[string]interface{}{"cancelled": true, "was_running": false}, nil
	}

	// Mark state as cancelled before worker.Stop() so the sweep goroutine's
	// fail() sees "cancelled" and doesn't overwrite it with "failed".
	h.mu.Lock()
	if h.progress.state != "complete" && h.progress.state != "failed" {
		h.progress.state = "cancelled"
		h.progress.completedAt = time.Now()
	}
	h.mu.Unlock()

	// arm.Stop physically halts the arm so the in-flight MoveThroughJointPositions
	// unwinds promptly; worker.Stop() then blocks until the goroutine exits.
	if err := h.arm.Stop(ctx, nil); err != nil {
		h.logger.Warnf("handeye: arm.Stop failed during cancel: %v", err)
	}
	h.worker.Stop()
	// StoppableWorkers rejects Add after Stop; recreate so future calibrate calls work.
	h.worker = utils.NewBackgroundStoppableWorkers()

	return map[string]interface{}{"cancelled": true, "was_running": true}, nil
}

func (h *handeye) sweepAndCapture(ctx context.Context, passID string, targetCount int, nextPose func() (spatialmath.Pose, error), onCaptured func(spatialmath.Pose), shouldStop func([]map[string]interface{}) bool) ([]map[string]interface{}, error) {
	fs, err := h.buildFrameSystem(ctx)
	if err != nil {
		return nil, err
	}

	stations := make([]map[string]interface{}, 0, targetCount)
	settleDur := time.Duration(h.cfg.SettleSeconds * float64(time.Second))
	attempt := 0
	consecutiveFailures := 0
	var totalPlanDur time.Duration
	defer func() {
		h.logger.Infof("handeye: sweep spent %s with the arm stationary while planning (%d captured / %d attempted)",
			totalPlanDur.Round(time.Millisecond), len(stations), attempt)
		logWorstStations(h.logger, stations, 3)
	}()

	// TODO: tailor the sweep-failure error to the dominant failure mode (unreachable → widen input_range_override; board-not-detected → camera setup).
	recordFailure := func(reason string) error {
		consecutiveFailures++
		if consecutiveFailures >= h.cfg.MaxConsecutiveFailures {
			return fmt.Errorf(
				"handeye: sweep gave up after %d consecutive failed attempts (%d total attempts, %d stations captured). Last failure: %s. Check workspace_bounds, input_range_override, and obstacle configuration",
				consecutiveFailures, attempt, len(stations), reason,
			)
		}
		return nil
	}

	for len(stations) < targetCount {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		attempt++
		h.mu.Lock()
		h.progress.positionsAttempted = attempt
		h.mu.Unlock()

		if err := h.checkArmHealth(ctx, attempt); err != nil {
			return nil, err
		}

		target, err := nextPose()
		if err != nil {
			return nil, fmt.Errorf("handeye: attempt %d next pose: %w", attempt, err)
		}

		planDur, planErr, execErr := h.planAndExecute(ctx, fs, h.armPoseGoal(target), passID)
		totalPlanDur += planDur
		if execErr != nil {
			return nil, fmt.Errorf("handeye: attempt %d execute failed, halting sweep: %w", attempt, execErr)
		}
		if planErr != nil {
			if capErr := recordFailure(planErr.Error()); capErr != nil {
				return nil, capErr
			}
			h.logger.Infof("handeye: attempt %d unreachable, skipping: %v", attempt, planErr)
			continue
		}

		select {
		case <-ctx.Done():
			return nil, ctx.Err()
		case <-time.After(settleDur):
		}

		stationID := len(stations) + 1
		detectArgs := map[string]interface{}{}
		if h.cfg.SaveCaptureImages {
			detectArgs["save_image"] = true
			detectArgs["pass_id"] = passID
			detectArgs["station_id"] = stationID
		}
		detectResp, err := h.tracker.DoCommand(ctx, map[string]interface{}{"detect": detectArgs})
		if err != nil {
			return nil, fmt.Errorf("handeye: attempt %d halted: %w", attempt, err)
		}

		numDetectedF, _ := detectResp["num_detected"].(float64)
		markerCountF, _ := detectResp["marker_count"].(float64)
		numDetected, markerCount := int(numDetectedF), int(markerCountF)

		boardInCamera, err := parseBoardPose(detectResp)
		if err != nil {
			joints, jerr := h.arm.JointPositions(ctx, nil)
			if jerr != nil {
				return nil, fmt.Errorf("handeye: read joints at attempt %d: %w", attempt, jerr)
			}
			logNoDetect(h.logger, attempt, numDetected, markerCount, jointsToFloats(joints))
			if capErr := recordFailure("board not detected"); capErr != nil {
				return nil, capErr
			}
			continue
		}

		actualEndPose, err := h.arm.EndPosition(ctx, nil)
		if err != nil {
			return nil, fmt.Errorf("handeye: read arm pose at attempt %d: %w", attempt, err)
		}
		joints, err := h.arm.JointPositions(ctx, nil)
		if err != nil {
			return nil, fmt.Errorf("handeye: read joints at attempt %d: %w", attempt, err)
		}

		reprojErr, _ := detectResp["reprojection_error_px"].(float64)
		stations = append(stations, map[string]interface{}{
			"T_be":                  poseToJSON(actualEndPose),
			"T_cw":                  poseToJSON(boardInCamera),
			"reprojection_error_px": reprojErr,
		})
		if h.cfg.SaveCaptureImages {
			savedImagePath, _ := detectResp["saved_image_path"].(string)
			h.saveStationMetadata(passID, stationID, actualEndPose, boardInCamera, reprojErr, savedImagePath)
		}
		consecutiveFailures = 0
		onCaptured(actualEndPose)
		h.mu.Lock()
		h.progress.positionsCaptured = len(stations)
		h.mu.Unlock()

		dist, tilt := boardDistanceAndTiltDeg(boardInCamera)
		logStationOk(h.logger, len(stations), attempt, reprojErr, numDetected, markerCount, dist, tilt, jointsToFloats(joints))

		if shouldStop(stations) {
			h.logger.Infof("handeye: quality gates passed at %d captures; stopping sweep early", len(stations))
			break
		}
	}
	return stations, nil
}

func (h *handeye) buildFrameSystem(ctx context.Context) (*referenceframe.FrameSystem, error) {
	fs, err := framesystem.NewFromService(ctx, h.fsService, nil)
	if err != nil {
		return nil, fmt.Errorf("handeye: build frame system: %w", err)
	}
	if len(h.cfg.InputRangeOverride) > 0 {
		if err = applyJointLimits(h.logger, fs, h.arm.Name().Name, h.cfg.InputRangeOverride); err != nil {
			return nil, fmt.Errorf("handeye: apply input_range_override: %w", err)
		}
	}
	for _, name := range h.cfg.AllowedCollisionObstacles {
		f := fs.Frame(name)
		if f == nil {
			return nil, fmt.Errorf("handeye: allowed_collision_obstacles entry %q is not a frame in the current frame system", name)
		}
		fs.RemoveFrame(f)
		h.logger.Infof("handeye: removed obstacle frame %q from planning frame system (allowed_collision_obstacles)", name)
	}
	for _, name := range h.cfg.FrozenFrames {
		f := fs.Frame(name)
		if f == nil {
			return nil, fmt.Errorf("handeye: frozen_frames entry %q is not a frame in the current frame system", name)
		}
		if len(f.DoF()) == 0 {
			return nil, fmt.Errorf("handeye: frozen_frames entry %q has no degrees of freedom to freeze", name)
		}
	}
	return fs, nil
}

func (h *handeye) armPoseGoal(target spatialmath.Pose) *armplanning.PlanState {
	return armplanning.NewPlanState(referenceframe.FrameSystemPoses{
		h.arm.Name().Name: referenceframe.NewPoseInFrame(referenceframe.World, target),
	}, nil)
}

func (h *handeye) planAndExecute(ctx context.Context, fs *referenceframe.FrameSystem, goal *armplanning.PlanState, passID string) (planDur time.Duration, planErr, execErr error) {
	armName := h.arm.Name().Name
	fsInputs, err := h.fsService.CurrentInputs(ctx)
	if err != nil {
		return 0, fmt.Errorf("get frame system inputs: %w", err), nil
	}
	for name := range fsInputs {
		if f := fs.Frame(name); f == nil || len(f.DoF()) == 0 {
			delete(fsInputs, name)
		}
	}

	startState := armplanning.NewPlanState(nil, fsInputs)

	constraints := motionplan.NewEmptyConstraints()
	for _, name := range h.cfg.FrozenFrames {
		constraints.AddFrozenFrameConstraint(motionplan.FrozenFrameConstraint{Frame: name})
	}
	req := &armplanning.PlanRequest{
		FrameSystem: fs,
		StartState:  startState,
		Goals:       []*armplanning.PlanState{goal},
		Constraints: constraints,
	}
	planStart := time.Now()
	plan, _, err := armplanning.PlanMotion(ctx, h.logger, req)
	planDur = time.Since(planStart)
	if err != nil {
		// A cancelled sweep is the common way a long plan ends, and SaveAsync drops saves on a dead ctx.
		h.maybeSavePlanRequest(context.WithoutCancel(ctx), passID, req, planDur, true)
		return planDur, fmt.Errorf("plan motion: %w", err), nil
	}
	h.maybeSavePlanRequest(ctx, passID, req, planDur, false)

	trajectory := make([][]referenceframe.Input, 0, len(plan.Trajectory()))
	for _, step := range plan.Trajectory() {
		for name, in := range step {
			if name != armName && !slices.Equal(in, fsInputs[name]) {
				return planDur, nil, fmt.Errorf("plan moves frame %q, but only arm %q is executed", name, armName)
			}
		}
		armInputs, err := step.GetFrameInputs(fs.Frame(armName))
		if err != nil {
			return planDur, fmt.Errorf("extract arm inputs from trajectory: %w", err), nil
		}
		trajectory = append(trajectory, armInputs)
	}

	if err := h.arm.MoveThroughJointPositions(ctx, trajectory, nil, nil); err != nil {
		h.saveFailureArtifacts(ctx, passID, req, trajectory, planDur)
		return planDur, nil, fmt.Errorf("execute trajectory: %w", err)
	}
	return planDur, nil, nil
}

// planSaveFilename returns the file to save a PlanRequest under, or ok=false
// if no save trigger fires. SaveAllPlans supersedes the slow-plan threshold
// to avoid double-saving. Failed plans get a distinct prefix so they can be
// told apart from slow-but-successful ones in the capture dir.
func planSaveFilename(cfg *Config, planDur time.Duration, failed bool) (string, bool) {
	prefix := "capture"
	if failed {
		prefix = "capture_failed"
	}
	switch {
	case cfg.SaveAllPlans:
		return prefix + "_plan_request.json", true
	case planDur.Milliseconds() > int64(cfg.SaveSlowPlanThresholdMs):
		return fmt.Sprintf("%s_slow_%dms_plan_request.json", prefix, planDur.Milliseconds()), true
	default:
		return "", false
	}
}

func (h *handeye) maybeSavePlanRequest(ctx context.Context, passID string, req *armplanning.PlanRequest, planDur time.Duration, failed bool) {
	filename, ok := planSaveFilename(h.cfg, planDur, failed)
	if !ok {
		return
	}
	sf := fileio.NewPlanRequestSaveFile(fileio.NewPlanRequestForSaving(req), passID, filename, time.Now(), planDur)
	h.fileSaver.SaveAsync(ctx, sf)
	h.logger.Infof("handeye: saved plan request (planning=%dms) pass=%s file=%s", planDur.Milliseconds(), passID, filename)
}

// Save failures are logged, not propagated — a bad save path must not sink the calibration.
func (h *handeye) saveStationMetadata(passID string, stationID int, armEndPose, boardInCamera spatialmath.Pose, reprojErr float64, imagePath string) {
	saveDir := file_utils.GetPathInCaptureDir(fmt.Sprintf("tag=%s", passID))
	if err := file_utils.EnsureDir(saveDir); err != nil {
		h.logger.Warnf("handeye: ensure station-metadata dir %q: %v", saveDir, err)
		return
	}
	meta := map[string]interface{}{
		"station_id":            stationID,
		"pass_id":               passID,
		"captured_at":           time.Now().Format(time.RFC3339),
		"calibration_type":      h.mode,
		"arm_end_pose":          poseToJSON(armEndPose),
		"board_in_camera":       poseToJSON(boardInCamera),
		"reprojection_error_px": reprojErr,
		"saved_image_path":      imagePath,
	}
	filename := fmt.Sprintf("station-%02d.json", stationID)
	payload, err := json.MarshalIndent(meta, "", "  ")
	if err != nil {
		h.logger.Warnf("handeye: marshal station metadata: %v", err)
		return
	}
	fullPath := filepath.Join(saveDir, filename)
	if err := os.WriteFile(fullPath, payload, 0o600); err != nil {
		h.logger.Warnf("handeye: write station metadata %q: %v", fullPath, err)
	}
}

func (h *handeye) saveFailureArtifacts(ctx context.Context, passID string, req *armplanning.PlanRequest, trajectory [][]referenceframe.Input, planDur time.Duration) {
	now := time.Now()
	saveDir := file_utils.GetPathInCaptureDir(fmt.Sprintf("tag=%s", passID))
	if err := file_utils.EnsureDir(saveDir); err != nil {
		h.logger.Warnw("failed to prepare failure-artifact dir", "dir", saveDir, "err", err)
		return
	}

	sf := fileio.NewPlanRequestSaveFile(fileio.NewPlanRequestForSaving(req), passID, "execute_failed_plan_request.json", now, planDur)
	h.fileSaver.SaveAsync(ctx, sf)

	if err := file_utils.SaveJsonFile(trajectory, saveDir, "execute_failed_trajectory.json", now); err != nil {
		h.logger.Warnw("failed to save execute_failed_trajectory.json", "err", err)
	}

	// Best-effort read of arm position at the moment of failure; failure to read
	// shouldn't stop us saving the trajectory/plan.
	armCtx, cancel := context.WithTimeout(context.WithoutCancel(ctx), 2*time.Second)
	defer cancel()
	armInputs, err := h.arm.CurrentInputs(armCtx)
	if err != nil {
		h.logger.Warnw("failed to read arm current position for failure artifact", "err", err)
		return
	}
	if saveErr := file_utils.SaveJsonFile(armInputs, saveDir, "execute_failed_arm_position.json", now); saveErr != nil {
		h.logger.Warnw("failed to save execute_failed_arm_position.json", "err", saveErr)
	}
}

type seedResult struct {
	ArmJoints        []float64
	ArmEndPose       spatialmath.Pose
	BoardInCamera    spatialmath.Pose
	SampleCenter     spatialmath.Pose
	LookAtPoint      r3.Vector
	ForwardInTarget  r3.Vector
	CameraInWorldEst spatialmath.Pose // eye-to-hand only
	CameraInArm      spatialmath.Pose // eye-in-hand only
	BoardInArm       spatialmath.Pose // eye-to-hand only
}

func (h *handeye) resolveCameraName(ctx context.Context) (string, error) {
	if h.cfg.TargetCamera != "" {
		return h.cfg.TargetCamera, nil
	}
	resp, err := h.tracker.DoCommand(ctx, map[string]interface{}{"camera": map[string]interface{}{}})
	if err != nil {
		return "", fmt.Errorf("handeye: ask pose_tracker for camera name: %w", err)
	}
	name, _ := resp["name"].(string)
	if name == "" {
		return "", fmt.Errorf("handeye: pose_tracker returned empty camera name; set target_camera on the handeye service to override")
	}
	return name, nil
}

func (h *handeye) seed(ctx context.Context) (*seedResult, error) {
	joints, err := h.arm.JointPositions(ctx, nil)
	if err != nil {
		return nil, fmt.Errorf("handeye: read arm joints: %w", err)
	}
	endPose, err := h.arm.EndPosition(ctx, nil)
	if err != nil {
		return nil, fmt.Errorf("handeye: read arm end position: %w", err)
	}

	detectResp, err := h.tracker.DoCommand(ctx, map[string]interface{}{"detect": map[string]interface{}{}})
	if err != nil {
		return nil, fmt.Errorf("handeye: pose_tracker detect: %w", err)
	}
	boardInCamera, err := parseBoardPose(detectResp)
	if err != nil {
		return nil, err
	}

	armName := h.arm.Name().Name
	armEndInWorld, err := h.fsService.TransformPose(ctx,
		referenceframe.NewPoseInFrame(armName, spatialmath.NewZeroPose()),
		referenceframe.World, nil)
	if err != nil {
		return nil, fmt.Errorf("handeye: transform arm end to world: %w", err)
	}

	cameraName, err := h.resolveCameraName(ctx)
	if err != nil {
		return nil, err
	}
	cameraInWorldPIF, err := h.fsService.TransformPose(ctx,
		referenceframe.NewPoseInFrame(cameraName, spatialmath.NewZeroPose()),
		referenceframe.World, nil)
	if err != nil {
		return nil, fmt.Errorf("handeye: transform camera %q to world: %w", cameraName, err)
	}
	cameraInWorld := cameraInWorldPIF.Pose()

	// Camera->board direction in camera frame; used as the local-forward axis for look-at.
	forwardInTarget := r3.Vector{Z: 1}
	if n := boardInCamera.Point().Norm(); n > 1e-9 {
		forwardInTarget = boardInCamera.Point().Mul(1.0 / n)
	}

	var sampleCenter spatialmath.Pose
	var lookAtPoint r3.Vector
	var cameraInWorldEst spatialmath.Pose
	var cameraInArm, boardInArm spatialmath.Pose
	if h.isEyeToHand() {
		boardInWorld := spatialmath.Compose(cameraInWorld, boardInCamera)
		boardInArm = spatialmath.Compose(spatialmath.PoseInverse(armEndInWorld.Pose()), boardInWorld)
		sampleCenter = boardInWorld
		lookAtPoint = cameraInWorld.Point()
		cameraInWorldEst = cameraInWorld
		// Board face points at the camera: use board->camera direction in board frame.
		cameraInBoard := spatialmath.PoseInverse(boardInCamera).Point()
		if n := cameraInBoard.Norm(); n > 1e-9 {
			forwardInTarget = cameraInBoard.Mul(1.0 / n)
		}
	} else {
		cameraInArm = spatialmath.Compose(spatialmath.PoseInverse(armEndInWorld.Pose()), cameraInWorld)
		boardInWorld := spatialmath.Compose(cameraInWorld, boardInCamera)
		sampleCenter = boardInWorld
		lookAtPoint = boardInWorld.Point()
	}

	return &seedResult{
		ArmJoints:        jointsToFloats(joints),
		ArmEndPose:       endPose,
		BoardInCamera:    boardInCamera,
		SampleCenter:     sampleCenter,
		LookAtPoint:      lookAtPoint,
		ForwardInTarget:  forwardInTarget,
		CameraInWorldEst: cameraInWorldEst,
		CameraInArm:      cameraInArm,
		BoardInArm:       boardInArm,
	}, nil
}

func (h *handeye) Status(_ context.Context) (map[string]interface{}, error) {
	h.mu.Lock()
	p := h.progress
	result := h.lastResult
	h.mu.Unlock()

	resp := map[string]interface{}{
		"state":               p.state,
		"positions_captured":  p.positionsCaptured,
		"positions_attempted": p.positionsAttempted,
	}
	if p.lastQuality != nil {
		resp["quality"] = p.lastQuality
	}
	if !p.startedAt.IsZero() {
		var elapsed time.Duration
		if p.completedAt.IsZero() {
			elapsed = time.Since(p.startedAt)
		} else {
			elapsed = p.completedAt.Sub(p.startedAt)
		}
		resp["elapsed_time"] = formatElapsed(elapsed)
	}
	if p.lastError != "" {
		resp["last_error"] = p.lastError
	}
	if p.state == "complete" && result != nil {
		for k, v := range result {
			resp[k] = v
		}
	}
	return resp, nil
}

func formatElapsed(d time.Duration) string {
	d = d.Round(time.Second)
	hours := int(d / time.Hour)
	d -= time.Duration(hours) * time.Hour
	mins := int(d / time.Minute)
	d -= time.Duration(mins) * time.Minute
	secs := int(d / time.Second)
	switch {
	case hours > 0:
		return fmt.Sprintf("%dh %dm %ds", hours, mins, secs)
	case mins > 0:
		return fmt.Sprintf("%dm %ds", mins, secs)
	default:
		return fmt.Sprintf("%ds", secs)
	}
}

func parseBoardPose(detectResp map[string]interface{}) (spatialmath.Pose, error) {
	raw, ok := detectResp["board_pose_mm"]
	if !ok || raw == nil {
		return nil, errors.New("handeye: board not detected (pose_tracker returned nil board_pose_mm)")
	}
	m, ok := raw.(map[string]interface{})
	if !ok {
		return nil, fmt.Errorf("handeye: unexpected board_pose_mm type: %T", raw)
	}
	t, err := parseFloat3(m, "translation")
	if err != nil {
		return nil, err
	}
	rvec, err := parseFloat3(m, "rvec")
	if err != nil {
		return nil, err
	}
	return spatialmath.NewPose(
		r3.Vector{X: t[0], Y: t[1], Z: t[2]},
		spatialmath.R3ToR4(r3.Vector{X: rvec[0], Y: rvec[1], Z: rvec[2]}),
	), nil
}

func parseFloat3(m map[string]interface{}, key string) ([3]float64, error) {
	var out [3]float64
	raw, ok := m[key]
	if !ok {
		return out, fmt.Errorf("handeye: missing %q in board pose", key)
	}
	slice, ok := raw.([]interface{})
	if !ok || len(slice) != 3 {
		return out, fmt.Errorf("handeye: %q is not a 3-element array (got %T)", key, raw)
	}
	for i, v := range slice {
		f, ok := v.(float64)
		if !ok {
			return out, fmt.Errorf("handeye: %q[%d] is not a float (got %T)", key, i, v)
		}
		out[i] = f
	}
	return out, nil
}

func jointsToFloats(joints []referenceframe.Input) []float64 {
	out := make([]float64, len(joints))
	for i, j := range joints {
		out[i] = float64(j)
	}
	return out
}

func poseToJSON(p spatialmath.Pose) map[string]interface{} {
	pt := p.Point()
	rvec := p.Orientation().AxisAngles().ToR3()
	return map[string]interface{}{
		"translation": []float64{pt.X, pt.Y, pt.Z},
		"rvec":        []float64{rvec.X, rvec.Y, rvec.Z},
	}
}

func applyJointLimits(logger logging.Logger, fs *referenceframe.FrameSystem, armName string, mods map[string]referenceframe.Limit) error {
	f := fs.Frame(armName)
	if f == nil {
		return fmt.Errorf("arm frame %q not found; input_range_override cannot be applied", armName)
	}
	sm, ok := f.(*referenceframe.SimpleModel)
	if !ok {
		return fmt.Errorf("can only override joints for SimpleModel for now, not %T", f)
	}

	resolved := make(map[string]referenceframe.Limit, len(mods))
	moveableNames := sm.MoveableFrameNames()
	existingLimits := sm.DoF()
	for key, limit := range mods {
		matched := false
		for i, name := range moveableNames {
			if key == name || key == strconv.Itoa(i) {
				existing := existingLimits[i]
				tightened := referenceframe.Limit{
					Min: math.Max(limit.Min, existing.Min),
					Max: math.Min(limit.Max, existing.Max),
				}
				if tightened.Min != limit.Min || tightened.Max != limit.Max {
					logger.Warnf(
						"input_range_override for arm %q joint %q would loosen limits: requested [%.6f, %.6f], model declares [%.6f, %.6f]; tightening to [%.6f, %.6f]",
						armName, name,
						limit.Min, limit.Max,
						existing.Min, existing.Max,
						tightened.Min, tightened.Max,
					)
				}
				resolved[name] = tightened
				matched = true
				break
			}
		}
		if !matched {
			return fmt.Errorf("can't find joint %q in arm %q", key, armName)
		}
	}

	newModel, err := referenceframe.NewModelWithLimitOverrides(sm, resolved)
	if err != nil {
		return err
	}
	return fs.ReplaceFrame(newModel)
}
