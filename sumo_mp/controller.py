"""External controller. The simulator remains responsible for vehicle dynamics."""

from dataclasses import dataclass, field
from math import isfinite
from collections import defaultdict, Counter
from collections.abc import Mapping
import csv
import importlib
import warnings
from pathlib import Path

from .core import Phase, movement_states, normalize_pressure, VEHICLE_WEIGHT_SCOPES, state_pair, select_phase, downstream_state, transition_state, continuous_movements
from .observe import Observer
from .transit_eligibility import TransitPolicy
from types import MappingProxyType
from .turning import (validate_turning, instantaneous_links, instantaneous_pairs,
                      conditional_rows, movement_receiving, discharge_rows)
from .observation_region import ObservationRegions, observation_lengths
from .performance import Profile, VARIABLES
from .network import LogicalNetwork, LogicalNetworkBuilder, net_from_config, normalize_classes
from .timing import (
    fixed_interval,
    variable_interval,
    effective_loss,
    storage_interval,
    PreparedLoad,
    StorageDecision,
    planned_grid_bounds,
)
from .capacity import ConflictIndex, MovementCapacityModel
from .weights import PassengerWeights, DEFAULT_VEHICLE_CLASSES, movement_mean_weights, upstream_mean_state_pair
from .permissions import PermissionLoad, ReceivingPool, effective_service, permission_storage_interval
from .network import canonical_class, _PERMISSION_CLASSES
from .simulation import BACKENDS, SOCKET_BACKENDS, import_backend, simulation_command
from .storage import MovementStorage
from .head_service import LaneHeadService
from .effective_service import (resolve_service_model, LaneReceivingSpace, DischargeFeedback,
                                corrected_rates, connection_storage_interval, lane_allocations)
from .extensions import (ObservationContext, PressureContext, ServiceContext, ArrivalContext, PhaseContext, SignalStatus,
                         validate_values, validate_movement_estimate, readonly)
from .green import GreenConstraint
from .diagnostics import DiagnosticSink, DiagnosticOptions
from .control_window import NativeSignal, validate_window
from .clearance import (Clearance, inherit_clearances, SwitchHistory, clearance_floor,
                        departing_states, direct_transition)


@dataclass
class Signal:
    """Runtime state of one traffic light, including its next decision and clearance stage."""
    phases: tuple[Phase, ...]
    current: int
    due: float
    movements: frozenset
    pending: int | None = None
    stage: str = 'green'
    stage_end: float = 0.0
    red_since: dict = field(default_factory=dict)
    movement_indices: dict = field(default_factory=dict)
    continuity: dict = field(default_factory=dict)
    background: frozenset = frozenset()
    green_since: float | None = None
    retained: dict = field(default_factory=dict)
    deployed_state: str = ''
    clearances: tuple[Clearance, ...] = ()
    phase_losses: tuple[float, ...] = ()
    switch_history: SwitchHistory = field(default_factory=SwitchHistory)
    transition_states: dict = field(default_factory=dict)
    direct: frozenset = frozenset()


def _warn_ignored_transit_options(policy, factor, lookahead, stop_aware):
    """Warn about explicit transit options that cannot change the result."""
    if policy is None:
        return
    if policy.distance_mode != 'decision-horizon':
        ignored = [name for name, value in (('transit_distance_factor', factor),
                   ('transit_lookahead_seconds', None if callable(policy.eligibility) else lookahead))
                   if value is not None]
        if ignored:
            warnings.warn(f"{' and '.join(ignored)} has no effect with transit distance mode "
                          f"'{policy.distance_mode}'", UserWarning, stacklevel=3)
    if policy.departure_lead_time > 0 and not stop_aware:
        warnings.warn('transit_departure_lead_time has no effect with transit_stop_aware=False',
                      UserWarning, stacklevel=3)


def tls_selection_error(available, requested):
    """Explain why no valid traffic light selection was made."""
    message = 'No valid traffic light IDs selected'
    if not available:
        return message + ': the network has no traffic lights'
    shown = ', '.join(sorted(available)[:20]) + (', ...' if len(available) > 20 else '')
    if requested is not None:
        unknown = [tls for tls in requested if tls not in set(available)]
        if unknown:
            return f'{message}: unknown {", ".join(unknown)}; available ({len(available)}): {shown}'
    return f'{message}; available ({len(available)}): {shown}'


class MPController:
    """Max-Pressure controller for an existing SUMO scenario.

    Use run() to start and manage a simulation, or initialize(api) and update()
    to integrate with an existing TraCI or libsumo connection. Pressure methods
    and fixed/variable timing are configured independently. Durations are in
    seconds, saturation flows in vehicles/hour and internal service rates in
    vehicles/second. The controller reads the current vehicle routes; it does
    not change routes, vehicle dynamics or scenario files.

    See the user guide for constructor options, capacity calibration and the
    assumptions behind signal transitions and downstream storage.
    """

    def __init__(
        self,
        sumocfg=None,
        *,
        pressure='cv-mp',
        length_weighted=None,
        timescale='fixed',
        decision_interval=15.0,
        switching_loss=None,
        kappa=1.6,
        min_interval=5.0,
        max_interval=60.0,
        yellow_time=3.0,
        all_red_time=1.0,
        clearance_mode='fixed',
        clearance_scope='departing',
        vehicle_types=None,
        flow_window=300.0,
        turning_window=300.0,
        turning_model='link',
        turning_mode='historical',
        saturation_flow=1800.0,
        stop_speed=0.1,
        tls_ids=None,
        service_rates=None,
        turn_ratios=None,
        free_flow_times=None,
        backend='traci',
        binary='sumo',
        seed=0,
        log_path=None,
        initial_phase='strict',
        topology='auto',
        net_file=None,
        vehicle_classes=None,
        channelized=True,
        min_logical_link_length=25.0,
        short_signal_lane_warning_length=5.0,
        observation_length=None,
        upstream_observation_length=None,
        downstream_observation_length=None,
        topology_report=None,
        right_turn_mode='movement_separate',
        capacity_factors=None,
        lane_saturation_flows=None,
        lane_shares=None,
        factor_overrides=None,
        capacity_report=None,
        observation=None,
        upstream_weight=None,
        downstream_weight=None,
        rho_max=0.9,
        interval_grid=1.0,
        load_estimator='auto',
        sample_penetration=None,
        selection_loss=None,
        service_weighting='total',
        service_model='auto',
        discharge_feedback=True,
        receiving_correction=True,
        feedback_recovery_intervals=2,
        feedback_min_green=3.0,
        feedback_min_waiting_cv=2,
        head_observation='auto',
        head_distance=3.0,
        max_red_time=None,
        storage_correction=None,
        storage_factor=0.9,
        jam_density=0.15,
        storage_capacities=None,
        storage_estimator=None,
        storage_mode='auto',
        storage_turning='route-intent',
        storage_sample_penetration=None,
        min_green_time=1.0,
        vehicle_weighting='none',
        vehicle_class_weights=None,
        vehicle_type_weights=None,
        zero_person_count_is_known=False,
        vehicle_weight=None,
        transit_stop_aware=True,
        transit_stop_classes=('bus', 'tram'),
        vehicle_weight_scope='both',
        reader_mode='auto',
        profile_path=None,
        upstream_estimator=None,
        downstream_estimator=None,
        turning_estimator=None,
        pressure_model=None,
        service_estimator=None,
        service_modifiers=(),
        arrival_estimator=None,
        phase_filters=(),
        max_green_time=None,
        phase_green_limits=None,
        constraint_policy='decision',
        diagnostic_options=None,
        retain_records=True,
        # Legacy keyword aliases, retained for existing scripts.
        cv_penetration=None,
        storage_cv_penetration=None,
        # Explicit opt-in; None preserves the v1.0.5 path.
        transit_eligibility=None,
        transit_distance_mode=None,
        transit_max_distance=None,
        transit_distance_factor=None,
        transit_departure_lead_time=None,
        transit_lookahead_seconds=None,
        vehicle_fixed_class_weights=None,
        vehicle_fixed_type_weights=None,
        vehicle_minimum_class_weights=None,
        vehicle_minimum_type_weights=None,
        vehicle_unknown_weight=1.0,
    ):
        # Capture original constructor parameters only for an explicitly requested manifest.
        supplied = dict(locals()) if isinstance(diagnostic_options,DiagnosticOptions) and 'manifest' in diagnostic_options.groups else None
        if supplied is not None: supplied.pop('self',None)
        # Observation scope and CV-MP are independent concepts. Normalize only
        # mode names here; exact SUMO vehicle type IDs are never rewritten.
        observation = 'subset' if observation == 'cv' else observation
        head_observation = 'subset' if head_observation == 'cv' else head_observation
        load_estimator = 'subset' if load_estimator == 'cv' else load_estimator
        storage_estimator = 'subset' if storage_estimator == 'cv' else storage_estimator
        if cv_penetration is not None:
            if sample_penetration is not None and sample_penetration != cv_penetration:
                raise ValueError('Conflicting sample_penetration and legacy cv_penetration')
            sample_penetration = cv_penetration
        if storage_cv_penetration is not None:
            if storage_sample_penetration is not None and storage_sample_penetration != storage_cv_penetration:
                raise ValueError('Conflicting storage_sample_penetration and legacy storage_cv_penetration')
            storage_sample_penetration = storage_cv_penetration
        if reader_mode not in ('auto', 'direct', 'subscription'):
            raise ValueError('Invalid reader mode')
        self.reader_mode = reader_mode
        if service_weighting not in ('total', 'lane-average'):
            raise ValueError('service_weighting must be total or lane-average')
        self.service_weighting = service_weighting
        if head_observation not in ('auto', 'none', 'all', 'subset'):
            raise ValueError('head_observation must be auto, none, all or subset')
        if not isfinite(head_distance) or head_distance <= 0:
            raise ValueError('head_distance must be positive finite metres')
        self.head_observation_requested = head_observation
        self.head_distance = float(head_distance)
        if max_red_time is not None and (not isfinite(max_red_time) or max_red_time <= 0):
            raise ValueError('max_red_time must be positive finite seconds or None')
        self.max_red_time = None if max_red_time is None else float(max_red_time)
        self.green = GreenConstraint(min_green_time, max_green_time, phase_green_limits, constraint_policy)
        self.sink = DiagnosticSink(diagnostic_options)
        self._supplied = supplied
        if self.sink.enabled('profile'):
            default_profile = Path(diagnostic_options.directory)/'profile.json'
            if profile_path is not None and Path(profile_path).resolve()!=default_profile.resolve():
                raise ValueError('diagnostic profile and explicit profile_path must agree; choose one')
            profile_path = default_profile
        self.profile = Profile(profile_path)
        self._closed = False
        self._diagnostic_preflight = False
        self._last_update_time = None
        self._run_metadata = None
        self.retain_records = bool(retain_records or log_path)
        self.decision_count = 0
        self.phase_change_count = 0
        self.upstream_estimator = upstream_estimator
        self.downstream_estimator = downstream_estimator
        self.turning_estimator = turning_estimator
        validate_turning(turning_model, turning_mode)
        self.turning_model, self.turning_mode = turning_model, turning_mode
        self._new_turning = (turning_model, turning_mode) != ('link', 'historical')
        self._discharge_turning = turning_mode == 'discharge'
        if self._new_turning and (turn_ratios is not None or turning_estimator is not None):
            raise ValueError('Built-in turning modes cannot be combined with turn_ratios or turning_estimator')
        if self._discharge_turning and pressure_model is not None:
            raise ValueError('discharge turning requires the built-in phase-specific pressure evaluation')
        if self._discharge_turning and (service_rates or service_estimator is not None or service_modifiers):
            raise ValueError('discharge turning requires physical lane service, not aggregate service overrides/providers')
        if self._discharge_turning and right_turn_mode != 'movement_separate':
            raise ValueError('discharge turning requires movement_separate pressure groups')
        self.pressure_model = pressure_model
        self.service_estimator = service_estimator
        self.service_modifiers = tuple(service_modifiers)
        self.phase_filters = tuple(phase_filters)
        self.arrival_estimator = arrival_estimator
        self._extensions = any(f is not None for f in (upstream_estimator, downstream_estimator,
             turning_estimator, pressure_model, service_estimator, arrival_estimator)) or bool(self.service_modifiers or self.phase_filters)
        if any(f is not None and not callable(f) for f in (upstream_estimator, downstream_estimator,
                turning_estimator, pressure_model, service_estimator, arrival_estimator, *self.service_modifiers, *self.phase_filters)):
            raise TypeError('Extension providers must be callable')
        if upstream_estimator is not None and upstream_weight is not None:
            raise ValueError('Choose upstream_estimator or upstream_weight, not both')
        if downstream_estimator is not None and downstream_weight is not None:
            raise ValueError('Choose downstream_estimator or downstream_weight, not both')
        if turning_estimator is not None and turn_ratios is not None:
            raise ValueError('Choose turning_estimator or turn_ratios, not both')
        if arrival_estimator is not None and load_estimator != 'auto':
            raise ValueError('arrival_estimator replaces load_estimator; leave load_estimator auto')
        if arrival_estimator is not None and timescale != 'variable':
            raise ValueError('arrival_estimator is only used by VT')
        self._owns_run = False
        self._load_models = {}
        self._service_movements = {}
        self._permission_phases = {}
        self._restricted = {}
        self._receiving_pools = {}
        self._restricted_receiving = set()
        if not (isinstance(topology, LogicalNetwork) or topology in ('auto', 'edge')):
            raise ValueError('topology must be auto, edge, or a compiled LogicalNetwork')
        if vehicle_classes is None:
            vehicle_classes = topology.vehicle_classes if isinstance(
                topology,
                LogicalNetwork
            ) else DEFAULT_VEHICLE_CLASSES
        vehicle_classes = normalize_classes(vehicle_classes)
        if vehicle_weighting not in ('none', 'passengers'):
            raise ValueError('vehicle_weighting must be none or passengers')
        if vehicle_weight is not None and (not callable(vehicle_weight)):
            raise TypeError('vehicle_weight must be callable')
        if vehicle_weight_scope not in VEHICLE_WEIGHT_SCOPES:
            raise ValueError('vehicle_weight_scope must be both, upstream or upstream-mean')
        self.vehicle_weight_scope = vehicle_weight_scope
        self.vehicle_weighting = vehicle_weighting
        self.transit_stop_aware = transit_stop_aware
        if isinstance(transit_stop_classes, str):
            raise TypeError('transit_stop_classes must be a collection')
        self.transit_stop_classes = tuple(transit_stop_classes)
        # Explicit new occupancy options must not be silently ignored by a custom callback.
        new_occupancy_options = (any(x is not None for x in (
            vehicle_fixed_class_weights, vehicle_fixed_type_weights,
            vehicle_minimum_class_weights, vehicle_minimum_type_weights))
            or vehicle_unknown_weight != 1.0)
        if new_occupancy_options and (vehicle_weighting != 'passengers' or vehicle_weight is not None):
            raise ValueError('New occupancy options require built-in passenger weighting without a custom vehicle_weight')
        model = PassengerWeights(
            vehicle_class_weights,
            vehicle_type_weights,
            zero_person_count_is_known=zero_person_count_is_known,
            fixed_by_class=vehicle_fixed_class_weights,
            fixed_by_type=vehicle_fixed_type_weights,
            minimum_by_class=vehicle_minimum_class_weights,
            minimum_by_type=vehicle_minimum_type_weights,
            unknown_weight=vehicle_unknown_weight
        )
        self.vehicle_weight = (
            vehicle_weight if vehicle_weight is not None else model if vehicle_weighting == 'passengers' else None
        )
        if (
            self.vehicle_weight is None
            and (vehicle_class_weights is not None or vehicle_type_weights is not None or zero_person_count_is_known)
        ):
            raise ValueError('Enable passenger weighting to use passenger fallback options')
        if self.vehicle_weight_scope == 'upstream-mean':
            if self.vehicle_weight is None:
                raise ValueError('upstream-mean requires passenger weighting or a custom vehicle_weight')
            if any(f is not None for f in (upstream_estimator, downstream_estimator, pressure_model)):
                raise ValueError('upstream-mean requires built-in state aggregation and pressure; custom per-vehicle state functions remain supported')
        if right_turn_mode not in ('movement_separate', 'approach_aggregate'):
            raise ValueError('Invalid right_turn_mode')
        self.topology, self.net_file, self.vehicle_classes = (topology, net_file, vehicle_classes)
        self.channelized, self.topology_report, self.right_turn_mode = (channelized, topology_report, right_turn_mode)
        self.upstream_observation_length, self.downstream_observation_length = observation_lengths(
            observation_length, upstream_observation_length, downstream_observation_length)
        if topology == 'edge' and any(x is not None for x in (self.upstream_observation_length, self.downstream_observation_length)):
            raise ValueError('Observation lengths require logical topology (auto or compiled LogicalNetwork)')
        self.regions = None
        self.min_logical_link_length = min_logical_link_length
        self.short_signal_lane_warning_length = short_signal_lane_warning_length
        self.network = None
        self.pressure_alias = {}
        self.capacity_model = MovementCapacityModel(
            saturation_flow,
            capacity_factors=capacity_factors,
            lane_saturation_flows=lane_saturation_flows,
            lane_shares=lane_shares,
            factor_overrides=factor_overrides
        )
        self.capacity_report = capacity_report
        self.free_flow_times = free_flow_times
        pressure, self.length_weighted = normalize_pressure(pressure, length_weighted)
        if timescale not in ('fixed', 'variable') or backend not in BACKENDS:
            raise ValueError('Invalid timescale or backend')
        numeric = [
            decision_interval,
            kappa,
            min_interval,
            max_interval,
            yellow_time,
            all_red_time,
            flow_window,
            turning_window,
            saturation_flow,
            stop_speed,
            rho_max,
            interval_grid,
            storage_factor,
            jam_density,
            min_green_time
        ]
        if (
            not all((isfinite(x) for x in numeric))
            or not (
                decision_interval > 0
                and 1 < kappa <= 2
                and (0 < min_interval <= max_interval)
                and (yellow_time > 0)
                and (all_red_time >= 0)
                and (flow_window > 0)
                and (turning_window > 0)
                and (saturation_flow > 0)
                and (stop_speed >= 0)
                and (0 <= rho_max < 1)
                and (interval_grid > 0)
                and (0 < storage_factor <= 1)
                and (jam_density > 0)
                and (min_green_time > 0)
            )
        ):
            raise ValueError('Invalid controller parameters')
        if initial_phase not in ('strict', 'first-green'):
            raise ValueError('initial_phase must be strict or first-green')
        self.initial_phase = initial_phase
        if isinstance(vehicle_types, str) or isinstance(tls_ids, str):
            raise TypeError('vehicle_types and tls_ids must be collections, not strings')
        self.sumocfg, self.pressure, self.timescale = (sumocfg, pressure, timescale)
        self.decision_interval, self.kappa = (decision_interval, kappa)
        self.transit_policy = TransitPolicy.optional(
            transit_eligibility, transit_distance_mode, transit_max_distance,
            transit_distance_factor, transit_departure_lead_time, transit_lookahead_seconds,
            decision_interval)
        _warn_ignored_transit_options(self.transit_policy, transit_distance_factor,
                                      transit_lookahead_seconds, transit_stop_aware)
        self.transit_eligibility_snapshot = MappingProxyType({})
        self.loss = effective_loss(
            yellow_time,
            all_red_time,
            None if isinstance(switching_loss, Mapping) else switching_loss
        )
        self.loss_by_tls = {
            tls: effective_loss(yellow_time, all_red_time, v)
            for tls, v in switching_loss.items()
        } if isinstance(switching_loss, Mapping) else {}
        if clearance_mode not in ('fixed', 'inherit'):
            raise ValueError('clearance_mode must be fixed or inherit')
        self.clearance_mode = clearance_mode
        if clearance_scope not in ('departing', 'intersection'):
            raise ValueError('clearance_scope must be departing or intersection')
        self.clearance_scope = clearance_scope
        self._switching_loss_override = switching_loss
        self._fixed_clearance = Clearance(yellow_time, all_red_time)
        self.selection_loss = selection_loss
        if selection_loss is not None:
            for x in selection_loss.values() if isinstance(selection_loss, Mapping) else [selection_loss]:
                effective_loss(yellow_time, all_red_time, x)
        self.rho_max, self.interval_grid = (rho_max, interval_grid)
        self.storage_correction = timescale == 'variable' if storage_correction is None else bool(storage_correction)
        if self.storage_correction and timescale != 'variable':
            raise ValueError('Storage correction is a VT-MP execution option')
        self.storage_factor, self.jam_density, self.min_green_time = (storage_factor, jam_density, min_green_time)
        # The old min_green_time also protected clearance/frame geometry. A
        # continuous-phase minimum may now span several decisions; the default
        # retains the original frame floor.
        self.storage_capacities = dict(storage_capacities or {})
        if any((not isfinite(v) or v <= 0 for v in self.storage_capacities.values())):
            raise ValueError('Invalid storage capacity override')
        if storage_mode not in ('auto', 'connection', 'movement', 'link'):
            raise ValueError('storage_mode must be auto, connection, movement or link')
        # Auto selects the new geometry-aware mode when logical topology is
        # available. Legacy aggregate overrides/callbacks retain their semantics.
        if storage_mode == 'auto':
            storage_mode = ('link' if self.storage_capacities or callable(storage_estimator) or (topology=='edge' and service_rates)
                            else ('movement' if service_rates else 'connection'))
        if storage_mode == 'movement' and (topology == 'edge' or self.storage_capacities or callable(storage_estimator)):
            raise ValueError('Movement storage needs logical topology; use storage_mode="link" for aggregate overrides/callbacks')
        if storage_mode == 'connection' and (self.storage_capacities or callable(storage_estimator) or service_rates):
            raise ValueError('Connection storage needs calibrated lane capacities; use movement/link for overrides')
        self.storage_mode = storage_mode
        if storage_turning not in ('route-intent', 'rolling'):
            raise ValueError('storage_turning must be route-intent or rolling')
        self.storage_turning = storage_turning
        self._movement_storage = None
        self.storage_estimator, self.storage_sample_penetration = (storage_estimator, storage_sample_penetration)
        self.load_estimator, self.sample_penetration = (load_estimator, sample_penetration)
        self.upstream_weight, self.downstream_weight = (upstream_weight, downstream_weight)
        if any((f is not None and (not callable(f)) for f in (upstream_weight, downstream_weight))):
            raise TypeError('Weight hooks must be callable')
        self.minimum, self.maximum, self.yellow, self.red = (min_interval, max_interval, yellow_time, all_red_time)
        self.sample_types = None if vehicle_types is None else frozenset(vehicle_types)
        # When no observation mode is specified, vehicle type IDs define the observed sample.
        self.observation = ('subset' if vehicle_types is not None else 'all') if observation is None else observation
        if self.observation not in ('all', 'subset'):
            raise ValueError('observation must be all or subset')
        self.types = self.sample_types if self.observation == 'subset' else None
        auto_load = load_estimator == 'auto'
        self._sample_only_load = False
        if auto_load:
            load_estimator = self.observation
            if load_estimator == 'subset' and sample_penetration is None:
                # Explicitly a sample rate, not an estimate of unobserved traffic.
                # Prefer a known fraction or a sample-based external arrival estimator.
                sample_penetration = 1.0
                self._sample_only_load = True
        self.load_estimator, self.sample_penetration = load_estimator, sample_penetration
        if storage_estimator is None:
            storage_estimator = self.observation
            self.storage_estimator = storage_estimator
        self.service_model = resolve_service_model(self.pressure, service_model)
        self.service_model_requested = service_model
        if type(feedback_recovery_intervals) is not int or feedback_recovery_intervals < 1:
            raise ValueError('feedback_recovery_intervals must be a positive integer')
        if not isfinite(feedback_min_green) or feedback_min_green <= 0 or type(feedback_min_waiting_cv) is not int or feedback_min_waiting_cv < 1:
            raise ValueError('Invalid discharge feedback thresholds')
        self.discharge_feedback = bool(discharge_feedback) and self.service_model == 'effective'
        self.receiving_correction = bool(receiving_correction) and self.service_model == 'effective'
        self.feedback_recovery_intervals = feedback_recovery_intervals
        self.feedback_min_green = float(feedback_min_green)
        self.feedback_min_waiting_cv = feedback_min_waiting_cv
        if self.service_model == 'effective' and service_rates:
            if service_model != 'auto':
                raise ValueError('Effective service requires lane calibration, not movement-only service_rates')
            warnings.warn('Movement-only service_rates: auto effective service falls back to nominal.', RuntimeWarning, stacklevel=2)
            self.service_model = 'nominal'
            self.discharge_feedback = self.receiving_correction = False
        self.head_observation = ('none' if self.service_model == 'nominal' else
                                 self.observation if head_observation == 'auto' else head_observation)
        if service_rates and self.head_observation != 'none':
            if head_observation != 'auto':
                raise ValueError('head observation requires lane calibration, not movement-only service_rates')
            warnings.warn('Movement-only service_rates: auto head observation disabled; use lane calibration to enable it.', RuntimeWarning, stacklevel=2)
            self.head_observation = 'none'
        if self.head_observation == 'subset' and not self.sample_types:
            raise ValueError('Subset head observation requires nonempty vehicle_types')
        if self.observation == 'subset':
            if self.head_observation == 'all':
                raise ValueError('Subset-only observation forbids all-vehicle head observation')
            if self.timescale == 'variable' and (load_estimator != 'subset' and self.arrival_estimator is None):
                raise ValueError('Subset-only VT requires subset load or arrival_estimator(context)')
            if self.storage_correction and storage_estimator != 'subset':
                raise ValueError('Subset-only VT requires subset storage observation')
        self._head_service = LaneHeadService() if self.head_observation != 'none' else None
        self._connection_storage = self.storage_correction and self.storage_mode == 'connection'
        self._lane_service = self._head_service or (LaneHeadService() if self.service_model == 'effective' or self._connection_storage or self._discharge_turning else None)
        self._receiving = self._vt_receiving = self._feedback = None
        if self.discharge_feedback:
            penetration = None if self._sample_only_load or self.observation == 'all' else sample_penetration
            if isinstance(penetration, Mapping): penetration = dict(penetration)
            if penetration is not None and any(not isfinite(x) or not 0<x<=1 for x in (penetration.values() if isinstance(penetration,dict) else (penetration,))):
                raise ValueError('Feedback sample_penetration must lie in (0,1]')
            self._feedback = DischargeFeedback(subset=self.observation=='subset', penetration=penetration,
                recovery=feedback_recovery_intervals, min_green=self.feedback_min_green, min_waiting=feedback_min_waiting_cv, vehicle_classes=self.vehicle_classes)
        if self.observation == 'subset' and (not self.sample_types):
            raise ValueError('Subset observation requires nonempty vehicle_types')
        if not (callable(load_estimator) or load_estimator in ('all', 'subset')):
            raise ValueError('load_estimator must be all, subset or callable')
        if not (callable(storage_estimator) or storage_estimator in ('all', 'subset')):
            raise ValueError('storage_estimator must be all, subset or callable')
        if load_estimator == 'subset':
            if not self.sample_types or sample_penetration is None:
                raise ValueError('subset load estimation requires types and penetration')
            for x in sample_penetration.values() if isinstance(sample_penetration, Mapping) else [sample_penetration]:
                if not isfinite(x) or not 0 < x <= 1:
                    raise ValueError('Invalid sample penetration')
        if storage_estimator == 'subset' and not self.sample_types:
            raise ValueError('subset storage estimation requires vehicle_types')
        if storage_estimator == 'subset' and self.storage_mode == 'link':
            if self.storage_sample_penetration is None and (not isinstance(sample_penetration, Mapping)):
                self.storage_sample_penetration = None if self._sample_only_load else sample_penetration
            if (
                not self.sample_types
                or self.storage_sample_penetration is None
                or (not isfinite(self.storage_sample_penetration))
                or (not 0 < self.storage_sample_penetration <= 1)
            ):
                raise ValueError('subset storage estimation requires types and scalar penetration')
        self.flow_window, self.turning_window, self.saturation, self.stop_speed = (
            flow_window,
            turning_window,
            saturation_flow / 3600,
            stop_speed
        )
        self.tls_ids, self.service_rates, self.turn_ratios = (tls_ids, service_rates or {}, turn_ratios)
        self.backend, self.binary, self.seed, self.log_path = (backend, binary, seed, log_path)
        self.signals = {}
        self.diagnostics = {}
        self.known = set()
        self.records = []
        self.observer = Observer(
            flow_window,
            self.types,
            turning_window,
            free_flow_times,
            vehicle_classes=self.vehicle_classes,
            load_types=self.sample_types,
            read_person_counts=self.vehicle_weight is not None,
            transit_stop_aware=self.transit_stop_aware,
            transit_stop_classes=self.transit_stop_classes,
            profile=self.profile
        )
        self.observer.strict_sample = self.observation == 'subset'
        self.api = None

    @property
    def cv_types(self):
        """Legacy alias for the configured observable vehicle types."""
        return self.sample_types

    @cv_types.setter
    def cv_types(self, value):
        self.sample_types = value

    @property
    def cv_penetration(self):
        """Legacy alias for sample_penetration."""
        return self.sample_penetration

    @cv_penetration.setter
    def cv_penetration(self, value):
        self.sample_penetration = value

    @property
    def storage_cv_penetration(self):
        """Legacy alias for storage_sample_penetration."""
        return self.storage_sample_penetration

    @storage_cv_penetration.setter
    def storage_cv_penetration(self, value):
        self.storage_sample_penetration = value

    def initialize(self, api, *, control_start=0., control_end=None):
        """Compile topology, validate programs, and initialize the controller.

        Optional start/end are seconds relative to the connection's current time.
        A scheduled window leaves native signals untouched until a safe takeover;
        callers must continue update()/simulationStep() through the soft release.
        """
        if self.api is not None:
            raise RuntimeError('Controller instances are single-use')
        control_start, control_end = validate_window(control_start, control_end)
        self._window_enabled = control_start != 0. or control_end is not None
        self._native_signals = {}
        self.sink.preflight()
        self._diagnostic_preflight = True
        self.step = float(api.simulation.getDeltaT())
        if not isfinite(self.step) or self.step <= 0:
            raise ValueError('Invalid SUMO step length')
        for value in (
            *((self.yellow, self.red) if self.clearance_mode == 'fixed' else ()),
            *((self.min_green_time,) if not self.green.active else ()),
            *((self.minimum, self.maximum, self.interval_grid) if self.timescale == 'variable' else ())
        ):
            if abs(value / self.step - round(value / self.step)) > 1e-07:
                raise ValueError('Clearance and VT bounds must align with SUMO step length')
        shortest = fixed_interval(
            self.decision_interval,
            self.step
        ).interval if self.timescale == 'fixed' else planned_grid_bounds(
            self.minimum,
            self.maximum,
            self.step,
            self.interval_grid
        )[0]
        if self.clearance_mode == 'fixed' and self.clearance_scope == 'intersection' and shortest < self.yellow + self.red + (self.min_green_time if not self.green.active else self.step) - 1e-08:
            raise ValueError('Decision interval must leave at least one green step after clearance')
        now = api.simulation.getTime()
        self._last_update_time = now
        self._window_origin = now
        self._window_start = now + control_start
        self._window_end = None if control_end is None else now + control_end
        if self._window_enabled:
            domain = api.trafficlight
            required = ('getPhase','getNextSwitch','setProgram','setPhase','setPhaseDuration')
            if any(not callable(getattr(domain, name, None)) for name in required):
                raise ValueError('Scheduled control requires native traffic-light phase/program APIs')
            self.diagnostics['control_window'] = {'origin':now,'start':self._window_start,
                'end':self._window_end,'tls':{}}
        available = tuple(api.trafficlight.getIDList())
        ids = available if self.tls_ids is None else tuple(self.tls_ids)
        if not ids or not set(ids) <= set(available):
            raise ValueError(tls_selection_error(available, self.tls_ids))
        if set(self.loss_by_tls) - set(ids) or (isinstance(
            self.selection_loss,
            Mapping
        ) and set(self.selection_loss) - set(ids)):
            raise ValueError('Loss overrides contain unselected or unknown TLS')
        # Logical topology is the default; explicit edge mode uses physical edges directly.
        if isinstance(self.topology, LogicalNetwork):
            self.network = self.topology
            if (
                (None if self.network.vehicle_classes is None else set(self.network.vehicle_classes))
                != (None if self.vehicle_classes is None else set(self.vehicle_classes))
            ):
                raise ValueError('Compiled topology and controller vehicle_classes must agree')
        elif self.topology == 'auto':
            path = self.net_file or (net_from_config(self.sumocfg) if self.sumocfg else None)
            if path is None and hasattr(api.simulation, 'getOption'):
                path = api.simulation.getOption('net-file')
            if not path:
                raise ValueError((
                    'Logical topology requires sumocfg, net_file or a compiled LogicalNetwork; use '
                    'topology="edge" for explicit physical-edge control'
                ))
            self.network = LogicalNetworkBuilder(
                path,
                vehicle_classes=self.vehicle_classes,
                channelized=self.channelized,
                min_logical_link_length=self.min_logical_link_length,
                short_signal_lane_warning_length=self.short_signal_lane_warning_length
            ).build()
        if self.network is not None:
            LogicalNetworkBuilder.warn_quality(self.network)
            self.diagnostics["network_quality_warnings"] = self.network.quality_warnings
            self.diagnostics["short_link_extensions"] = self.network.short_link_extensions
            self.diagnostics["short_link_unresolved"] = self.network.short_link_unresolved
            if self.sink.enabled('topology'): self.sink.emit('topology',self.network.report())
            if self.topology_report:
                self.network.write_report(self.topology_report)
            # Detect a mismatched physical network rather than silently controlling a different topology.
            runtime_edges = {api.lane.getEdgeID(l) for l in api.lane.getIDList()}
            if not set(self.network.edges) <= runtime_edges:
                raise ValueError('Compiled topology contains edges absent from the running SUMO network')
        lane_edges = {}

        def edge_of(lane):
            if lane not in lane_edges:
                lane_edges[lane] = api.lane.getEdgeID(lane)
            return lane_edges[lane]

        def pair(a, b):
            x, y = (edge_of(a), edge_of(b))
            if self.network is None:
                return (x, y)
            if (x, y) not in self.network.connections:
                return None
            return (self.network.edge_to_link[x], self.network.edge_to_link[y])

        def allowed(a, b):
            if self.network is None:
                return True
            x, y = (edge_of(a), edge_of(b))
            return any(
                str(c.get('fromLane')) == a.rsplit('_', 1)[-1]
                and str(c.get('toLane')) == b.rsplit('_', 1)[-1]
                for c in self.network.connections.get((x, y), ())
            )

        def permissions(i, a, b):
            x, y = (edge_of(a), edge_of(b))
            classes = (
                self.network.edges[x].lanes[int(a.rsplit('_', 1)[-1])][2]
                & self.network.edges[y].lanes[int(b.rsplit('_', 1)[-1])][2]
            )
            return self.capacity_model.conflicts.allowed_classes(tls, i, a, b, classes)
        # Conflict metadata must include connections outside the observed vehicle classes.
        conflict_path = self.network.source if self.network is not None else self.net_file
        if conflict_path is None and self.sumocfg:
            conflict_path = net_from_config(self.sumocfg)
        self.capacity_model.conflicts = ConflictIndex(conflict_path)
        # Read all movements for downstream turn fallbacks, including uncontrolled TLS.
        links_by_tls = {}
        raw_groups_by_tls = {}
        for tls in available:
            groups = tuple(api.trafficlight.getControlledLinks(tls))
            raw_groups_by_tls[tls] = groups
            links = tuple((tuple(((a, b) for a, b, *_ in group if a and b and allowed(a, b))) for group in groups))
            links_by_tls[tls] = links
            self.known.update((pair(a, b) for group in links for a, b in group if pair(a, b) is not None))
        self.diagnostics['unused_signal_indices'] = {}
        if self.clearance_mode == 'inherit':
            self.diagnostics['inherited_clearances'] = {}
        for tls in ids:
            links = links_by_tls[tls]
            active = api.trafficlight.getProgram(tls)
            logic = next((p for p in api.trafficlight.getAllProgramLogics(tls) if p.programID == active), None)
            if logic is None:
                raise ValueError(f'{tls}: no active program')
            # SUMO can retain unused indices after connections are deleted. Never
            # compact indices: real connections and conflict metadata use their original
            # positions. Only raw (unfiltered) empty groups or trailing unused slots
            # can be neutralized; filtered-out vehicle classes may still be controlled.
            raw_groups = raw_groups_by_tls[tls]
            current = api.trafficlight.getRedYellowGreenState(tls)
            original_states = tuple((p.state for p in logic.phases))
            occupied = {i for i, group in enumerate(raw_groups) if group}
            required = max(occupied, default=-1) + 1
            width = max(len(raw_groups), len(current), *(len(s) for s in original_states))
            if any((len(s) < required for s in (*original_states, current))):
                raise ValueError(
                    f'{tls}: phase length mismatch: a state omits a real controlled link '
                    f'(requires at least {required} characters)'
                )
            unused = tuple((i for i in range(width) if i not in occupied))

            def normalize(state):
                return ''.join((state[i] if i in occupied else 'r' for i in range(width)))
            if unused:
                self.diagnostics['unused_signal_indices'][tls] = unused
                warnings.warn(
                    f'{tls}: unused signal indices {unused}; keeping original indices '
                    'and setting unused states to red.',
                    RuntimeWarning,
                    stacklevel=2
                )
            links = links + ((),) * (width - len(links))
            candidates = tuple((normalize(s) for s in original_states))
            states = (
                tuple(dict.fromkeys((s for s in candidates if any((c in 'Gg' for c in s)) and set(s) <= set('rGgs'))))
            )
            current = normalize(current)
            # Fixed shares include every legal movement, not only those green in this phase.
            extra = defaultdict(set)
            if self.network is not None:
                stop_lanes = {a for group in links for a, b in group}
                for (a, b), cs in self.network.connections.items():
                    m = (self.network.edge_to_link[a], self.network.edge_to_link[b])
                    if m[0] == m[1]:
                        continue
                    for conn in cs:
                        lane = f"{a}_{conn.get('fromLane')}"
                        if lane in stop_lanes:
                            extra[lane].add(m)
            matrix = self.capacity_model.build(
                tls,
                links,
                states,
                pair,
                self.service_rates.get(tls),
                extra,
                permissions=permissions if self.network is not None else None
            )
            phases = [Phase(state, rates) for state, rates in matrix.items() if rates]
            if self.service_weighting == 'lane-average':
                counts = self.capacity_model.movement_lane_counts[tls]
                if any(counts.get(m, 0) <= 0 for p in phases for m in p.service):
                    raise ValueError(f'{tls}: service movement has no physical normalization lane')
            if not phases:
                raise ValueError(f'{tls}: no usable service phase')
            states = tuple((p.state for p in phases))
            if self._window_enabled:
                # NEMA/ring-barrier and other special logic types cannot safely
                # be resumed by selecting a single ordinary phase index.
                if active == 'online':
                    raise ValueError(f'{tls}: scheduled control requires a native program, not an already externally controlled TLS')
                logic_type = int(getattr(logic, 'type', 0))
                if logic_type not in (0, 3, 5):
                    raise ValueError(f'{tls}: scheduled soft handover is unsupported for native program type {logic_type}')
                if any(not isfinite(float(p.duration)) or float(p.duration) <= 0 for p in logic.phases):
                    raise ValueError(f'{tls}: native program has invalid phase durations')
                self._native_signals[tls] = NativeSignal(active, tuple(logic.phases), frozenset(occupied), width, logic_type)
                self.diagnostics['control_window']['tls'][tls] = {'status':'waiting','program':active,'events':[],
                    'decisions':0,'first_decision':None,'last_decision':None}
                # Compile during a native transition without writing any state.
                if current not in states:
                    current = states[0]
            elif current not in states:
                if self.initial_phase != 'first-green' or abs(now) > 1e-08 or api.vehicle.getIDList():
                    raise ValueError(
                        f'{tls}: start at an approved green phase, not a transition; '
                        'first-green is only permitted in an empty simulation at t=0. '
                        'Use control_start (CLI: --control-start SECONDS) for a soft takeover '
                        'from the native program'
                    )
                current = states[0]
            self.signals[tls] = Signal(
                tuple(phases), states.index(current), now,
                frozenset(pair(a, b) for group in links for a, b in group),
            )
            signal = self.signals[tls]
            if self.clearance_mode == 'inherit':
                if active == 'online':
                    raise ValueError(f'{tls}: inherited clearance requires a native signal program')
                signal.clearances = inherit_clearances(tls, logic, candidates, states, self.step, scope=self.clearance_scope)
                override = self._switching_loss_override
                if isinstance(override, Mapping):
                    override = override.get(tls)
                signal.phase_losses = tuple(c.loss(override) for c in signal.clearances)
                floor = self.min_green_time if not self.green.active else self.step
                if len(signal.phases) > 1:
                    for i,c in enumerate(signal.clearances):
                        if self.clearance_scope == 'departing' and all(j==i or direct_transition(states[i],state) for j,state in enumerate(states)):
                            continue
                        if self.timescale == 'fixed':
                            if shortest < c.total + floor - 1e-8:
                                raise ValueError(f'{tls}: fixed interval too short for inherited clearance plus green')
                        else:
                            minimum = clearance_floor(self.minimum, c, floor, self.interval_grid)
                            try:
                                planned_grid_bounds(minimum, self.maximum, self.step, self.interval_grid)
                            except ValueError as exc:
                                raise ValueError(f'{tls}: VT maximum interval too short for inherited clearance plus green') from exc
                self.diagnostics['inherited_clearances'][tls] = {'program':active,'phases':[
                    {'phase':i,'state':p.state,'yellow':c.yellow,'all_red':c.all_red,'loss':loss}
                    for i,(p,c,loss) in enumerate(zip(signal.phases,signal.clearances,signal.phase_losses))]}
            # Default compatibility: the initial approved phase is considered
            # already available for selection. Explicit limits
            # start the unknown-age initial phase clock at attach.
            signal.green_since = now if self.green.active else None
            for i, group in enumerate(links):
                for a, b in group:
                    m = pair(a, b)
                    if m is not None:
                        signal.movement_indices.setdefault(m, set()).add(i)
            self._compile_transitions(signal)
            if self.clearance_mode == 'fixed' and self.clearance_scope == 'departing':
                needs_clearance = any(i!=j and (i,j) not in signal.direct
                                      for i in range(len(signal.phases)) for j in range(len(signal.phases)))
                floor = self.min_green_time if not self.green.active else self.step
                if shortest < floor + (self._fixed_clearance.total if needs_clearance else 0.) - 1e-8:
                    raise ValueError(f'{tls}: Decision interval must leave at least one green step after clearance')
            if self._lane_service is not None:
                if self.network is not None:
                    head_permissions = permissions
                else:
                    # Edge mode has no compiled class-aware capacity matrix.
                    # Still respect physical lane/via restrictions for head service.
                    universe = frozenset(self.vehicle_classes or _PERMISSION_CLASSES)
                    lane_permissions = {}
                    for lane in {l for group in links for a,b in group for l in (a,b)}:
                        allowed_classes = frozenset(canonical_class(x) for x in api.lane.getAllowed(lane))
                        disallowed_classes = frozenset(canonical_class(x) for x in api.lane.getDisallowed(lane))
                        lane_permissions[lane] = (frozenset() if 'all' in disallowed_classes else
                            (universe if not allowed_classes or 'all' in allowed_classes else universe & allowed_classes) - disallowed_classes)
                    def head_permissions(i, a, b):
                        return self.capacity_model.conflicts.allowed_classes(tls,i,a,b,lane_permissions[a] & lane_permissions[b])
                self._lane_service.compile(tls, phases, links, pair, edge_of, self.capacity_model, head_permissions, lane_length=api.lane.getLength)
                if self._feedback is not None:
                    self._feedback.compile(tls, raw_groups, self._lane_service.phases[tls][0])
            if self.network is not None:
                self._permission_phases[tls] = tuple((self.capacity_model.resources[tls, p.state] for p in phases))
                self._restricted[tls] = self.capacity_model.restricted[tls]
        self.green.validate(self.signals, self.step)
        if set(self.service_rates) - set(ids):
            raise ValueError('service_rates contains unselected or unknown TLS')
        self.capacity_model.validate_used()
        if self.sink.enabled('capacity'):
            self.sink.emit('capacity',{'lanes':self.capacity_model.rows,'movements':self.capacity_model.override_rows,
                                       'permissions':self.capacity_model.permission_rows})
        if self.capacity_report:
            self.capacity_model.write_report(self.capacity_report)
        self.diagnostics['unknown_conflicts'] = sum(('unknown' in r['conflicts'] for r in self.capacity_model.rows))
        if self.diagnostics['unknown_conflicts']:
            warnings.warn(
                (
                    'Some permissive connection conflicts could not be resolved; using opposed factors. See'
                    ' capacity report.'
                ),
                RuntimeWarning,
                stacklevel=2
            )
        if self.network is not None:
            controlled = {m for s in self.signals.values() for m in s.movements}
            observed = {link for m in controlled for link in m}
            # Include only states on these links, but every legal onward movement from them.
            self.known = {m for m in self.network.movements if m[0] in observed}
            self.observer = Observer(
                self.flow_window,
                self.types,
                self.turning_window,
                self.free_flow_times,
                network=self.network,
                observed_links=observed,
                vehicle_classes=self.vehicle_classes,
                load_types=self.sample_types,
                read_person_counts=self.vehicle_weight is not None,
                transit_stop_aware=self.transit_stop_aware,
                transit_stop_classes=self.transit_stop_classes,
                profile=self.profile
            )
            if self.upstream_observation_length is not None or self.downstream_observation_length is not None:
                self.regions = ObservationRegions(
                    self.network, self.upstream_observation_length,
                    self.downstream_observation_length, links=observed)
                self.diagnostics['observation_regions'] = self.regions.report()
                if self.regions.active:
                    self.observer.regions = self.regions
            if self.right_turn_mode == 'approach_aggregate':
                # Optional approach aggregation changes pressure only, not physical arrival rates.
                directions = defaultdict(set)
                for (a, b), cs in self.network.connections.items():
                    m = (self.network.edge_to_link[a], self.network.edge_to_link[b])
                    if m in self.known and any((c.get('tl') for c in cs)):
                        directions[m].update((c.get('dir') for c in cs))
                straight = defaultdict(set)
                for m, ds in directions.items():
                    if ds == {'s'}:
                        straight[m[0]].add(m)
                rights = {m for m, ds in directions.items() if ds and ds <= {'r', 'R'}}
                for bp in self.network.bypasses:
                    rights.add((
                        self.network.edge_to_link[bp['approach'][0]],
                        self.network.edge_to_link[bp['bypass'][0]]
                    ))
                for m in rights:
                    if len(straight[m[0]]) == 1:
                        self.pressure_alias[m] = next(iter(straight[m[0]]))
        self.diagnostics['unserved_movements'] = {
            tls: sorted(s.movements - {m for p in s.phases for m in p.service}) for tls,
            s in self.signals.items() if s.movements - {m for p in s.phases for m in p.service}
        }
        if self.timescale == 'variable' and self.diagnostics['unserved_movements']:
            warnings.warn(
                (
                    'Some controlled movements have no modeled phase service; positive arrivals on them '
                    'will produce infinite VT load. Supply calibrated service_rates. See '
                    'controller.diagnostics.'
                ),
                RuntimeWarning,
                stacklevel=2
            )
        # Freeze existing approved green states, only after validation of all selected TLS.
        self.observer.reader_mode = (
            ('subscription' if self._owns_run and self.backend in SOCKET_BACKENDS else 'direct')
            if self.reader_mode == 'auto' else self.reader_mode
        )
        self._service_movements = {tls: {m for p in sig.phases for m in p.service} for tls, sig in self.signals.items()}
        if self.timescale == 'variable':
            self._load_models = {tls: PreparedLoad(sig.phases) for tls, sig in self.signals.items()}
        if self.timescale == 'variable':
            for tls, ms in self._restricted.items():
                if ms:
                    self._load_models[tls] = PermissionLoad(self._permission_phases[tls])
        self.diagnostics['permission_restricted_movements'] = (
            {tls: sorted(ms) for tls, ms in self._restricted.items() if ms}
        )
        # Only built-in pressure models without priority/custom weights may
        # omit fields. Public Observer.observe still reads full states by default.
        full = any((f is not None for f in (self.upstream_weight, self.downstream_weight, self.vehicle_weight)))
        full = full or self._extensions or self.sink.enabled('vehicles')
        self.observer.strict_sample = self.observation == 'subset'
        self.observer.track_onward = self.turning_model == 'movement'
        self.observer.discharge_observation = self._discharge_turning
        self.observer.include_lane = self._extensions or self.sink.enabled('vehicles')
        self._need_speed = full or self.pressure == 'q-halt' or self._discharge_turning
        self._need_position = full or self.pressure == 'pw' or bool(self.regions and self.regions.active)
        fields = set(VARIABLES)
        if not self._need_speed:
            fields.discard('getSpeed')
        if not self._need_position and (not self.transit_stop_aware):
            fields.discard('getLanePosition')
        if self.head_observation == 'all':
            fields.update(('getLanePosition', 'getLaneID'))
        if self.storage_correction and self.storage_mode == 'movement':
            fields.update(('getLaneID', 'getLanePosition', 'getSpeed'))
            self.observer.storage_tail_enabled = True
            self.observer.storage_types = self.sample_types if self.storage_estimator == 'subset' else None
            receiving = {b for s in self.signals.values() for p in s.phases for a, b in p.service if b is not None}
            self._movement_storage = MovementStorage(
                self.network, receiving, jam_density=self.jam_density, factor=self.storage_factor,
                stop_speed=self.stop_speed, cv_types=self.observer.storage_types, turning=self.storage_turning,
            )
            self._movement_storage.trace_enabled = self.sink.enabled('storage')
            self.diagnostics['movement_storage_lanes'] = len(self._movement_storage.lanes)
        if self.service_model == 'effective' or self._connection_storage:
            fields.update(('getLaneID','getLanePosition','getSpeed'))
            self.observer.include_lane = True
            self._need_speed = self._need_position = True
            self._target_lanes={tls:{c.target for entries,_,_ in compiled for cs in entries.values() for c in cs}
                                for tls,(compiled,_) in self._lane_service.phases.items()}
            lengths = {k:api.lane.getLength(k) for k in set().union(*self._target_lanes.values())}
            if self.receiving_correction:
                self._receiving = LaneReceivingSpace(lengths,self.jam_density,self.storage_factor,self.stop_speed)
            if self._connection_storage:
                self._vt_receiving = self._receiving if self._receiving is not None and self.storage_estimator == self.observation else LaneReceivingSpace(lengths,self.jam_density,self.storage_factor,self.stop_speed)
        if self._discharge_turning:
            fields.update(('getLaneID','getLanePosition','getSpeed'))
        self.observer.reader_fields = fields
        self.observer.initialize(api)
        if self.storage_correction and self.storage_mode == 'link':
            if self.network is not None:
                base = {
                    a: self.jam_density * sum(
                        L for e in link.edges for L, _, _ in self.network.edges[e].lanes.values()
                    )
                    for a, link in self.network.links.items()
                }
            else:
                base = {a: self.jam_density * L for a, L in self.observer.lane_metres.items()}
            if set(self.storage_capacities) - set(base):
                raise ValueError('Unknown storage link override')
            base.update(self.storage_capacities)
            self.storage_capacities = base
            if self.network is not None:
                # Physical pools group identical permissions, never count a shared lane twice.
                receiving = {b for s in self.signals.values() for p in s.phases for a, b in p.service if b is not None}
                for b in receiving:
                    groups = defaultdict(dict)
                    for e in self.network.links[b].edges:
                        for i, (length, speed, allowed_classes) in self.network.edges[e].lanes.items():
                            groups[allowed_classes][f'{e}_{i}'] = length * self.jam_density
                    total = sum((sum(lanes.values()) for lanes in groups.values()))
                    self._receiving_pools[b] = tuple((
                        (classes, tuple(lanes), self.storage_capacities[b] * sum(lanes.values()) / total) for classes,
                        lanes in groups.items()
                    ))
                    if len(groups) > 1:
                        self._restricted_receiving.add(b)
                if callable(self.storage_estimator) and self._restricted_receiving:
                    raise ValueError((
                        'Aggregate external storage occupancy cannot resolve permission-restricted receiving '
                        'lanes; use all or subset storage estimator'
                    ))
                self.observer.storage_lanes = frozenset(self._restricted_receiving)
        self.observer.track_classes = any(self._restricted.values()) or bool(self._restricted_receiving) or self._extensions
        if self._sample_only_load and self.timescale == 'variable' and self.arrival_estimator is None:
            warnings.warn('Subset-only VT without sample_penetration uses observed sample arrival rates, not total demand estimates.', RuntimeWarning, stacklevel=2)
        self.diagnostics['permission_restricted_receiving_links'] = sorted(self._restricted_receiving)
        self.api = api
        if self.sink.enabled('manifest'):
            from . import __version__
            import hashlib
            from xml.etree import ElementTree as ET
            paths = []
            if self.sumocfg and Path(self.sumocfg).is_file():
                cfg = Path(self.sumocfg).resolve(); paths.append(cfg)
                for tag in ('net-file','route-files','additional-files','weight-files'):
                    for item in ET.parse(cfg).getroot().iter(tag):
                        paths.extend((cfg.parent/x.strip()).resolve() for x in item.get('value','').split(',') if x.strip())
            if self.net_file: paths.append(Path(self.net_file).resolve())
            self.sink.emit('manifest', {'version':__version__,'constructor':self._supplied,'run':self._run_metadata,'inputs_sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in set(paths) if p.is_file()},
                'observation':self.observation, 'vehicle_types':self.sample_types, 'pressure':self.pressure, 'length_weighted':self.length_weighted,
                'timescale':self.timescale, 'decision_interval':self.decision_interval, 'loss':self.loss,'loss_by_tls':self.loss_by_tls,
                'selection_loss':self.selection_loss, 'kappa':self.kappa,'rho_max':self.rho_max,'min_interval':self.minimum,'max_interval':self.maximum,'interval_grid':self.interval_grid,
                'yellow':self.yellow,'all_red':self.red,'clearance_mode':self.clearance_mode,'clearance_scope':self.clearance_scope,'green_limits':self.green.default,'phase_green_limits':self.green.overrides,'constraint_policy':self.green.policy,'max_red_time':self.max_red_time,
                'storage_correction':self.storage_correction,'storage_mode':self.storage_mode,'storage_estimator':self.storage_estimator,'storage_sample_penetration':self.storage_sample_penetration,'storage_factor':self.storage_factor,'jam_density':self.jam_density,'storage_turning':self.storage_turning,
                'load_estimator':self.load_estimator,'sample_penetration':self.sample_penetration,'sample_only_load':self._sample_only_load and self.arrival_estimator is None and self.timescale=='variable','flow_window':self.flow_window,'turning_window':self.turning_window,'turning_model':self.turning_model,'turning_mode':self.turning_mode,
                'service_weighting':self.service_weighting,'service_model':self.service_model,'discharge_feedback':self.discharge_feedback,'receiving_correction':self.receiving_correction,'feedback_recovery_intervals':self.feedback_recovery_intervals,'feedback_min_green':self.feedback_min_green,'feedback_min_waiting_cv':self.feedback_min_waiting_cv,'head_observation':self.head_observation,'head_distance':self.head_distance,'seed':self.seed,'step':self.step,
                'vehicle_weighting':self.vehicle_weighting,'stop_speed':self.stop_speed,'binary':self.binary,'backend':self.backend,
                'providers':{k:getattr(self,k) for k in ('upstream_estimator','downstream_estimator','turning_estimator','pressure_model','service_estimator','service_modifiers','arrival_estimator','phase_filters','upstream_weight','downstream_weight','vehicle_weight')},
                'phases':{tls:s.phases for tls,s in self.signals.items()},'diagnostics':self.diagnostics})
        for tls, signal in self.signals.items():
            if self._window_enabled:
                signal.due = float('inf')
                signal.stage = 'native'
                signal.green_since = None
            else:
                self._apply(tls, signal, signal.phases[signal.current].state, now, signal.phases[signal.current].service)

    def _window_event(self, tls, event, now, **details):
        native = self._native_signals[tls]
        entry = self.diagnostics['control_window']['tls'][tls]
        entry['status'] = native.status
        row = {'event':event,'time':now,'relative_time':now-self._window_origin,**details}
        entry['events'].append(row)
        if event == 'takeover': entry['takeover_time'] = now
        if event == 'release': entry['release_time'] = now
        if self.sink.enabled('control_window'):
            self.sink.emit('control_window',row,time=now,tls=tls)

    def _advance_native_window(self, tls, s, now):
        """Called after observation/feedback, before any new MP decision."""
        native = self._native_signals[tls]
        domain = self.api.trafficlight
        ended = self._window_end is not None and now >= self._window_end-1e-8
        if native.status == 'waiting':
            if ended:
                native.status = 'skipped'
                self._window_event(tls,'window_skipped',now,reason='no_safe_takeover_before_end')
                return False
            raw = domain.getRedYellowGreenState(tls)
            native.observe_native(raw,now)
            state = native.normalize(raw)
            if state is not None:
                served = self._served_during(s,state)
                for m in s.movements:
                    if m in served:
                        s.red_since[m] = None
                    elif s.red_since.get(m) is None:
                        s.red_since[m] = now
            if now < self._window_start-1e-8:
                return False
            active = domain.getProgram(tls)
            if active != native.program:
                if native.blocked_program != active:
                    native.blocked_program = active
                    self._window_event(tls,'takeover_deferred',now,reason='native_program_changed',active_program=active)
                return False
            phases = tuple(p.state for p in s.phases)
            index = domain.getPhase(tls)
            if (state not in phases or index not in native.matching(state)):
                return False  # native yellow/all-red/unapproved phase continues naturally
            remaining = native.remaining_green(domain,tls,now,self.step)
            # Keep native's scheduled remaining green before the first MP decision.
            # If no decision can occur within the window, leave native in charge.
            if self._window_end is not None and now+remaining >= self._window_end-1e-8:
                return False
            age = native.native_age(domain,tls,raw,now)
            native.native_index = index
            native.status = 'active'
            s.current = phases.index(state)
            s.pending = None
            s.stage = 'green'
            s.stage_end = now
            s.green_since = now-age
            s.due = now + remaining
            self._apply(tls,s,state,now,s.phases[s.current].service)
            self._window_event(tls,'takeover',now,program=native.program,native_phase=index,
                               state=state,first_decision=s.due,native_green_age=age)
            return True
        if native.status != 'active':
            native.observe_native(domain.getRedYellowGreenState(tls),now)
            return False
        # A concurrent native schedule/program change has taken ownership away.
        # Do not overwrite that external owner; report rather than fight it.
        active_program = domain.getProgram(tls)
        external_change = active_program != 'online' or native.normalize(domain.getRedYellowGreenState(tls)) != s.deployed_state
        if external_change:
            native.observe_native(domain.getRedYellowGreenState(tls),now)
            native.status = 'interrupted'
            s.stage, s.pending, s.due, s.deployed_state = 'native', None, float('inf'), ''
            self._window_event(tls,'control_interrupted',now,reason='external_signal_change',active_program=active_program)
            return False
        return True

    def _release_native_window(self, tls, s, now):
        """Restore the original program in the same green, never jump to phase 0."""
        native = self._native_signals[tls]
        domain = self.api.trafficlight
        state = s.phases[s.current].state
        index = native.restore_index(state)
        age = max(0.,now-s.green_since) if s.green_since is not None else 0.
        remaining = native.remaining_on_restore(index,age,self.step)
        # No simulation step between these operations. The restored native
        # phase must have identical occupied signal indications.
        domain.setProgram(tls,native.program)
        domain.setPhase(tls,index)
        domain.setPhaseDuration(tls,remaining)
        if domain.getProgram(tls) != native.program or native.normalize(domain.getRedYellowGreenState(tls)) != state:
            raise RuntimeError(f'{tls}: native program did not restore the expected green state')
        native.status = 'released'
        native.observe_native(domain.getRedYellowGreenState(tls),now)
        s.stage, s.pending, s.due, s.deployed_state = 'native', None, float('inf'), ''
        entry = self.diagnostics['control_window']['tls'][tls]
        self._window_event(tls,'release',now,program=native.program,native_phase=index,
                           state=state,remaining_green=remaining,mp_green_age=age,
                           first_decision=entry['first_decision'],last_decision=entry['last_decision'],decisions=entry['decisions'])
        if self.sink.enabled('signals'):
            self.sink.emit('signals',{'event':'release','state':domain.getRedYellowGreenState(tls),
                                      'served':tuple(s.phases[s.current].service)},time=now,tls=tls)

    def _clearance(self, s, index=None):
        return s.clearances[s.current if index is None else index] if s.clearances else self._fixed_clearance

    def _compile_transitions(self, s):
        local = self.clearance_scope == 'departing'
        s.continuity = {(i, j): continuous_movements(a, b, s.movement_indices,
                            all_red=self._clearance(s,i).all_red > 0, departing=local)
                        for i, a in enumerate(s.phases) for j, b in enumerate(s.phases)}
        s.transition_states = {}
        direct = set()
        for i,a in enumerate(s.phases):
            for j,b in enumerate(s.phases):
                red = self._clearance(s,i).all_red > 0
                states = (departing_states(a.state,b.state) if local else
                          (transition_state(a.state,b.state,all_red=red), 'r'*len(a.state)))
                s.transition_states[i,j] = states
                if local and direct_transition(a.state,b.state):
                    direct.add((i,j))
        s.direct = frozenset(direct)
        s.retained = {(i,j): self._served_during(s, states[0])
                      for (i,j),states in s.transition_states.items()}
        # Only invariant background service (all target connections and rates
        # continuous across every possible change) is uncontrollable by choice.
        # Keep single-phase storage diagnostics rather than suppress them.
        s.background = (frozenset.intersection(*s.continuity.values())
                        if len(s.phases) > 1 else frozenset())

    def _served_during(self, s, state):
        return {m for m, indices in s.movement_indices.items()
                if any(state[i] in 'Ggs' for i in indices)}

    def _apply(self, tls, s, state, now, served=()):
        """Red clocks follow deployed service permissions, not planned phases."""
        with self.profile.measure('signal_execution'):
            self.api.trafficlight.setRedYellowGreenState(tls, state)
        s.deployed_state = state
        self.profile.count('signal_state_writes')
        if self.sink.enabled('signals'):
            self.sink.emit('signals', {'state':state,'served':tuple(sorted(served))},time=now,tls=tls)
        for m in s.movements:
            if m in served:
                s.red_since[m] = None
            elif s.red_since.get(m) is None:
                s.red_since[m] = now

    def _losses(self, tls):
        loss = self.loss_by_tls.get(tls, self.loss)
        sel = self.selection_loss.get(tls, loss) if isinstance(self.selection_loss, Mapping) else self.selection_loss
        return (loss, loss if sel is None else sel)

    def _class_offered(self, now, tls, s, shared, external=None):
        legal = self.capacity_model.legal_classes[tls]
        if external is not None or callable(self.load_estimator):
            values = external if external is not None else self.load_estimator(now, tls)
            result = defaultdict(float)
            for k, v in values.items():
                if not isfinite(v) or v < 0:
                    raise ValueError('Invalid external arrival rate')
                if not v:
                    continue
                if isinstance(k, tuple) and len(k) == 2 and isinstance(k[0], tuple):
                    m, cls = k
                    cls = canonical_class(cls)
                else:
                    m = k
                    if m not in s.movements:
                        continue
                    classes = legal.get(m, set())
                    if m in self._restricted[tls] and len(classes) != 1:
                        raise ValueError(
                            f'{tls}: external arrival estimator requires (movement, vehicle_class) keys '
                            f'for permission-restricted movement {m}'
                        )
                    cls = next(iter(sorted(classes)), '__unserved__')
                if m in s.movements:
                    result[m, cls] += v
            return dict(result)

        def fraction(m):
            if self.load_estimator != 'subset':
                return 1.0
            if isinstance(self.sample_penetration, Mapping):
                if m not in self.sample_penetration:
                    raise ValueError(f'Missing sample penetration for {m}')
                return self.sample_penetration[m]
            return self.sample_penetration
        return {k: v / fraction(k[0]) for k, v in shared.items() if k[0] in s.movements}

    def _permission_storage(self, tls, s, chosen, timing, loss, shortest, occupancy, lane_occupancy, physical_classes):
        resources = tuple(r for r in self._permission_phases[tls][chosen] if r.movement not in s.background)
        receiving = {}
        possible = {}
        for r in resources:
            m = r.movement
            b = m[1]
            if b is None:
                continue
            if m not in possible:
                legal = self.capacity_model.legal_classes[tls][m]
                # Include observed current and recent arrivals independently of sample pressure eligibility.
                possible[m] = physical_classes.get(m, set()) or legal & self.observer.seen_classes or legal
            if b not in receiving:
                pools = self._receiving_pools[b]
                receiving[b] = tuple((ReceivingPool(
                    str(i), classes, k, sum((lane_occupancy.get(l, 0.0) for l in lanes))
                    if b in self._restricted_receiving
                    else occupancy.get(b, 0.0)
                ) for i, (classes, lanes, k) in enumerate(pools)))
        return permission_storage_interval(
            tuple((r for r in resources if r.movement[1] is not None)),
            receiving,
            possible,
            timing.interval,
            loss,
            factor=self.storage_factor,
            step=self.step,
            minimum=shortest,
            interval_grid=self.interval_grid
        )

    def _offered(self, now, tls, s, shared=None, external=None):
        if external is not None or callable(self.load_estimator):
            values = external if external is not None else self.load_estimator(now, tls)
            if any((not isfinite(v) or v < 0 for v in values.values())):
                raise ValueError('Invalid external arrival rate')
            total = defaultdict(float)
            for k, v in values.items():
                m = k[0] if isinstance(k, tuple) and len(k) == 2 and isinstance(k[0], tuple) else k
                if m in s.movements:
                    total[m] += v
            return {m: total[m] for m in s.movements}
        cv = self.load_estimator == 'subset'
        values = self.observer.offered(now, self.step, cv=cv) if shared is None else shared
        if not cv:
            return {m: values.get(m, 0.0) for m in s.movements}

        def fraction(m):
            if isinstance(self.sample_penetration, Mapping):
                if m not in self.sample_penetration:
                    raise ValueError(f'Missing sample penetration for {m}')
                return self.sample_penetration[m]
            return self.sample_penetration
        return {m: values.get(m, 0.0) / fraction(m) for m in s.movements}

    def _discharge_allocations(self,tls,s,i,interval,departure,scoring,effective_trace,heads,class_u):
        """Potential mass by physical incoming lane and movement, no shared-lane duplication."""
        compiled = self._lane_service.phases[tls][0][i]
        entries, nominal, resources = compiled
        rates, spaces = Counter(), {}
        if effective_trace is not None:
            for row in effective_trace:
                lane,target = row['connection']
                rates[lane,row['movement'],target] += row['effective_rate']
                spaces[target] = row['receiving_space']
        else:
            # Reuse the physical lane/movement share allocation. Known heads
            # may replace that allocation just as in the existing service model.
            for lane,c,rate in lane_allocations(compiled,heads or {},class_u,self._restricted.get(tls,())):
                rates[lane,c.movement,c.target] += rate
        totals = Counter()
        for (lane,m,target),rate in rates.items():
            totals[m] += rate
        # Never exceed the actual movement rate used for scoring (before
        # lane-average weighting). A provider with no lane allocation is not
        # accepted by the discharge mode.
        for (lane,m,target),rate in tuple(rates.items()):
            rates[lane,m,target] = rate * min(1.,scoring.get(m,0.)/totals[m]) if totals[m]>0 else 0.
        by_lane = Counter()
        for (lane,m,target),rate in rates.items(): by_lane[lane] += rate
        direct = i==s.current or (s.current,i) in s.direct
        old_entries = self._lane_service.phases[tls][0][s.current][0]
        transition = s.transition_states[s.current,i]
        connection_mass, target_mass = [], Counter()
        for (lane,m,target),rate in rates.items():
            # A lane budget is a single physical resource. Use calibrated
            # saturation and do not multiply by destination lane count.
            cap = self.capacity_model.lane_rates.get(lane,self.saturation)
            rate *= min(1.,cap/by_lane[lane]) if by_lane[lane]>0 else 0.
            connections = [c for c in entries.get(lane,()) if c.movement==m and c.target==target]
            old = {(c.signal_index,c.target):c.rate for c in old_entries.get(lane,()) if c.movement==m}
            # A retained connection gets the full frame only when its old
            # physical rate also supports the new allocation. Otherwise use
            # the shorter target green (conservative for a rate increase).
            retained = bool(connections) and all(
                old.get((c.signal_index,c.target),0.) >= c.rate-1e-10 and
                transition[0][c.signal_index] in 'Ggs' and
                (departure.all_red<=0 or transition[1][c.signal_index] in 'Ggs') for c in connections)
            green = max(0.,interval if direct or retained else interval-departure.total)
            if rate>0 and green>0:
                mass=rate*green
                connection_mass.append((lane,m,target,mass,green,connections))
                target_mass[target]+=mass
        # The existing effective-rate calculation uses its scoring green;
        # recheck its shared receiving space against our physical horizon.
        budgets, greens, eligible = Counter(), {}, {}
        for lane,m,target,mass,green,connections in connection_mass:
            if target in spaces and target_mass[target]>0:
                mass *= min(1.,max(0.,spaces[target])/target_mass[target])
            if mass<=1e-12: continue
            budgets[lane,m]+=mass
            greens[lane,m]=max(greens.get((lane,m),0.),green)
            classes = None if any(c.allowed is None for c in connections) else frozenset().union(*(c.allowed for c in connections))
            if (lane,m) not in eligible: eligible[lane,m]=classes
            elif eligible[lane,m] is None or classes is None: eligible[lane,m]=None
            else: eligible[lane,m]=eligible[lane,m] | classes
        return {key:(mass,greens[key]) for key,mass in budgets.items()}, eligible

    def update(self, *, now=None):
        """Observe vehicles and advance signals at the current simulation step.

        Call once before every simulationStep() after initialize(). The optional
        now argument must match the simulator time. Decisions are asynchronous;
        signals that are not due retain their current phase or clearance stage.
        """
        if self.api is None:
            raise RuntimeError('Initialize controller first')
        api = self.api
        now = api.simulation.getTime() if now is None else now
        self._last_update_time = now
        # Preserve event tracking on every step, defer pressure-only state construction.
        build_states = any(
            now + 1e-08 >= s.due
            and (s.pending is None or (
                now + 1e-08 >= s.stage_end and not (s.stage == 'yellow' and self._clearance(s).all_red > 0)
            ))
            for tls,s in self.signals.items()
            if not self._window_enabled or (self._native_signals[tls].status == 'active' and
                (self._window_end is None or now < self._window_end-1e-8))
        )
        with self.profile.measure('observation'):
            vehicles = self.observer.observe(
                api,
                now,
                build_states=build_states,
                need_speed=self._need_speed,
                need_position=self._need_position
            )
        if self._feedback is not None:
            with self.profile.measure('discharge_feedback_observation'):
                teleporting = api.simulation.getStartingTeleportIDList() if hasattr(api.simulation,'getStartingTeleportIDList') else ()
                self._feedback.step(now,self.observer.reader,self.signals,teleporting)
        self.profile.count('updates')
        self.profile.count('state_build_steps', int(build_states))
        self.profile.count('vehicle_states', len(vehicles))
        # Advance actual transitions before reading red clocks or making decisions.
        due = []
        for tls, s in self.signals.items():
            if self._window_enabled and not self._advance_native_window(tls,s,now):
                continue
            if s.pending is not None and now + 1e-08 >= s.stage_end:
                if s.stage == 'yellow' and self._clearance(s).all_red > 0:
                    state = s.transition_states[s.current,s.pending][1]
                    self._apply(tls, s, state, now, self._served_during(s,state))
                    s.stage, s.stage_end = ('red', now + self._clearance(s).all_red)
                else:
                    if s.clearances:
                        s.switch_history.complete(now, s.current)
                    s.current, s.pending = (s.pending, None)
                    s.stage = 'green'
                    s.green_since = now
                    self._apply(tls, s, s.phases[s.current].state, now, s.phases[s.current].service)
            if s.pending is None and now + 1e-08 >= s.due:
                if self._window_enabled and self._window_end is not None and now >= self._window_end-1e-8:
                    self._release_native_window(tls,s,now)
                else:
                    due.append((tls, s))
        if not due:
            return
        if self._receiving is not None:
            self._receiving.snapshot(vehicles,self.types)
        if self._vt_receiving is not None and self._vt_receiving is not self._receiving:
            self._vt_receiving.snapshot(vehicles,self.sample_types if self.storage_estimator=='subset' else None)
        waiting_feedback = self._feedback.waiting(vehicles,self.stop_speed,self.observer.reader) if self._feedback is not None else None
        storage_stock = Counter(v.movement for v in vehicles) if self._connection_storage and self.storage_estimator=='all' else None
        # Only pressure states use virtual regions. All physical occupancy,
        # arrival/turn events, lane-head service and feedback use full states.
        clipped = bool(self.regions and self.regions.active)
        u_vehicles = self.regions.project(vehicles, self.observer.previous, now, 'upstream') if clipped else vehicles
        d_vehicles = self.regions.project(vehicles, self.observer.previous, now, 'downstream') if clipped else vehicles
        # New eligibility is an upstream-only pressure projection. Do not edit
        # the physical observations, legacy downstream beta or visit clocks.
        if self.transit_policy is not None:
            decisions = self.transit_policy.snapshot(
                api, vehicles, now, self.network, self.signals, self.transit_stop_classes,
                self.types, stop_aware=self.transit_stop_aware)
            self.transit_eligibility_snapshot = MappingProxyType(decisions)
            u_vehicles = self.transit_policy.project(u_vehicles, decisions)
        # Context construction is opt-in. The reader has already filtered vehicle types;
        # filter again at the public boundary to protect against custom observers.
        ctx = None
        if self._extensions:
            sample = tuple(v for v in vehicles if self.types is None or v.type_id in self.types)
            known = frozenset(self.known | {v.movement for v in sample} | set().union(*(s.movements for _,s in due)))
            ctx = ObservationContext(now,self.step,self.observation,sample,known,
                readonly({a:link.length for a,link in self.network.links.items()} if self.network is not None else self.observer.link_lengths),
                readonly(self.observer.offered(now,self.step,cv=self.observation=='subset')),
                readonly(self.observer.offered_by_class(now,self.step,cv=self.observation=='subset')),
                readonly(self.observer.turns(known,{v.movement for v in sample})),
                tuple(v for v in u_vehicles if self.types is None or v.type_id in self.types) if clipped or self.transit_policy is not None else None,
                tuple(v for v in d_vehicles if self.types is None or v.type_id in self.types) if clipped else None,
                readonly(self.regions.lengths(self.network, 'upstream')) if clipped else None,
                readonly(self.regions.lengths(self.network, 'downstream')) if clipped else None)
        if self.sink.accepts('vehicles',now):
            selected = self.sink.options.tls_ids
            links = None if selected is None else {a for tls in selected if tls in self.signals for m in self.signals[tls].movements for a in m if a is not None}
            self.sink.emit('vehicles', {'observation':self.observation,'vehicles':tuple(v for v in vehicles if (self.types is None or v.type_id in self.types) and (links is None or v.movement[0] in links))},time=now)
        heads = None
        if self._head_service is not None:
            with self.profile.measure('lane_head_observation'):
                heads = self._head_service.read(api, [tls for tls,_ in due], vehicle_reader=self.observer.reader,
                    mode=self.head_observation, cv_types=self.sample_types or (), distance=self.head_distance, stop_speed=self.stop_speed,
                    resolve_target=self.service_model=='effective')
        mean_scope = self.vehicle_weight_scope == 'upstream-mean'
        # Compute the common upstream mean on the exact eligible, projected
        # upstream sample. Pool aliased movements before averaging vehicles.
        means = (movement_mean_weights(u_vehicles, self.vehicle_weight, self.types,
                                       aliases=self.pressure_alias) if mean_scope else None)
        individual_weight = None if mean_scope else self.vehicle_weight
        class_u = {} if any((self._restricted.get(tls) for tls, s in due)) else None
        with self.profile.measure('state_aggregation'):
            if self.transit_policy is None and not clipped and self.upstream_estimator is None and self.downstream_estimator is None:
                u, d = state_pair(
                    vehicles, self.pressure, self.types, self.stop_speed,
                    length_weighted=self.length_weighted,
                    upstream_weight=self.upstream_weight, downstream_weight=self.downstream_weight,
                    vehicle_weight=individual_weight, vehicle_weight_scope='both' if mean_scope else self.vehicle_weight_scope,
                    upstream_by_class=class_u
                )
            else:
                # An aggregate provider replaces its side entirely. Do not
                # execute the corresponding built-in/custom per-vehicle weights.
                u = {} if self.upstream_estimator is not None else movement_states(
                    u_vehicles,self.pressure,self.types,self.stop_speed,length_weighted=self.length_weighted,
                    weight=self.upstream_weight,vehicle_weight=individual_weight,class_states=class_u)
                d = {} if self.downstream_estimator is not None else movement_states(
                    d_vehicles,self.pressure,self.types,self.stop_speed,side='downstream',length_weighted=self.length_weighted,
                    weight=self.downstream_weight,vehicle_weight=individual_weight if self.vehicle_weight_scope=='both' else None)
        if self.upstream_estimator is not None:
            u, replacement_classes = validate_movement_estimate(self.upstream_estimator(ctx),name='upstream_estimator',allowed=ctx.movements,require_classes=class_u is not None)
            if class_u is not None: class_u = replacement_classes
        if self.downstream_estimator is not None:
            d, _ = validate_movement_estimate(self.downstream_estimator(ctx),name='downstream_estimator',allowed=ctx.movements)
        turn_states = set(u) | set(d)
        if clipped:
            turn_states.update(v.movement for v in vehicles if v.pressure_eligible and v.movement[1] is not None
                               and (self.types is None or v.type_id in self.types))
        with self.profile.measure('turn_estimation'):
            turns = (validate_values(self.turning_estimator(ctx),name='turning_estimator',allowed=ctx.movements)
                     if self.turning_estimator is not None else self.turn_ratios if self.turn_ratios is not None else self.observer.turns(
                self.known,
                turn_states
            ))
        physical_turns = turns
        turn_rows = None
        raw_upstream = u
        sample_by_lane = defaultdict(list)
        if self._new_turning:
            turn_sample = tuple(v for v in vehicles if self.types is None or v.type_id in self.types)
            if self.turning_model == 'link':
                turns = instantaneous_links(turn_sample, physical_turns)
            else:
                turn_rows = conditional_rows(self.known | turn_states, physical_turns,
                    self.observer._onward_events.counts,
                    instantaneous_pairs(turn_sample) if self.turning_mode == 'instantaneous' else None)
                if self._discharge_turning:
                    for v in turn_sample:
                        if v.lane_id is not None and v.lane_position is not None:
                            sample_by_lane[v.lane_id].append(v)
        if self.pressure_alias:

            def aggregate(values):
                grouped = defaultdict(float)
                for m, w in values.items():
                    grouped[self.pressure_alias.get(m, m)] += w
                return dict(grouped)
            u, d, turns = (aggregate(u), aggregate(d), aggregate(turns))
            if class_u is not None:
                grouped = defaultdict(float)
                for (m, cls), v in class_u.items():
                    # mapping movement -> veh/s; external source owns its observations
                    grouped[self.pressure_alias.get(m, m), cls] += v
                class_u = dict(grouped)
        with self.profile.measure('downstream_state'):
            downstream = downstream_state(turns, d)
            receiving_by_movement = (movement_receiving(turn_rows,d,raw_upstream,self.pressure_alias)
                                     if turn_rows is not None else None)
        shared = None
        if self.timescale == 'variable' and self.arrival_estimator is None and (not callable(self.load_estimator)):
            with self.profile.measure('arrival_estimation'):
                shared = self.observer.offered(now, self.step, cv=self.load_estimator == 'subset')
        class_shared = None
        if (
            self.timescale == 'variable'
            and self.arrival_estimator is None and (not callable(self.load_estimator))
            and any((self._restricted.get(tls) for tls, s in due))
        ):
            class_shared = self.observer.offered_by_class(now, self.step, cv=self.load_estimator == 'subset')
        occupancy = {}
        lane_occupancy = {}
        physical_classes = defaultdict(set)
        if self.storage_correction and self._movement_storage is not None:
            storage_turns = physical_turns if self.turning_estimator is not None else self.turn_ratios if self.turn_ratios is not None else self.observer.turns(
                self.known, {v.movement for v in vehicles if self.observer.storage_types is None
                             or v.type_id in self.observer.storage_types}, storage=True)
            self._movement_storage.snapshot(vehicles, storage_turns)
        elif self.storage_correction and not self._connection_storage:
            if callable(self.storage_estimator):
                occupancy = self.storage_estimator(now)
            else:
                cv = self.storage_estimator == 'subset'
                scale = 1 / self.storage_sample_penetration if cv else 1.0
                occupancy = {
                    a: n * scale
                    for a, n in Counter(
                        v.movement[0] for v in vehicles if not cv or v.type_id in self.sample_types
                    ).items()
                }
            if any((not isfinite(v) or v < 0 for v in occupancy.values())):
                raise ValueError('Invalid storage occupancy')
            if self.observer.track_classes:
                for v in vehicles:
                    physical_classes[v.movement].add(v.vehicle_class)
                for (m, cls), rate in self.observer.offered_by_class(now, self.step, cv=self.observation=='subset').items():
                    if rate > 0:
                        physical_classes[m].add(cls)
                if self._restricted_receiving:
                    lane_occupancy = {l: n * scale for l, n in Counter((
                        self.observer.previous[v.vehicle_id].lane
                        for v in vehicles
                        if v.movement[0] in self._restricted_receiving
                        and (not cv or v.type_id in self.sample_types)
                    )).items()}
                    if None in lane_occupancy:
                        raise ValueError('Missing physical lane occupancy in permission-restricted receiving link')
        # Demand eligibility uses observed vehicles, not the selected pressure
        # weight (e.g. zero-weight moving vehicles under Halt-Q-MP).
        active = set()
        if self.max_red_time is not None or self.log_path or self.sink.enabled('constraints') or self.sink.enabled('decisions'):
            active = {self.pressure_alias.get(v.movement, v.movement) for v in vehicles
                      if v.pressure_eligible and (self.types is None or v.type_id in self.types)}
        for tls, s in due:
            loss, sel_loss = self._losses(tls)
            departure = self._clearance(s)
            phase_loss = loss
            vt_minimum = self.minimum
            history_count = 0
            if s.clearances:
                phase_loss = s.phase_losses[s.current]
                average, history_count = s.switch_history.average(now, self.flow_window, s.phase_losses)
                loss = average if self.timescale == 'variable' else phase_loss
                override = self.selection_loss.get(tls) if isinstance(self.selection_loss, Mapping) else self.selection_loss
                sel_loss = phase_loss if override is None else override
                if self.timescale == 'variable' and any(j!=s.current and (s.current,j) not in s.direct for j in range(len(s.phases))):
                    vt_minimum = clearance_floor(self.minimum, departure,
                        self.min_green_time if not self.green.active else self.step, self.interval_grid)
            if self.timescale == 'variable':
                with self.profile.measure('arrival_estimation'):
                    restricted = bool(self._restricted.get(tls))
                    external = None
                    if self.arrival_estimator is not None:
                        ac = ArrivalContext(ctx,tls,frozenset(s.movements),frozenset(self._restricted.get(tls,())))
                        external = validate_values(self.arrival_estimator(ac),name='arrival_estimator')
                        for k in external:
                            m = k[0] if isinstance(k,tuple) and len(k)==2 and isinstance(k[0],tuple) else k
                            if m not in s.movements: raise ValueError(f'arrival_estimator: unknown movement {m}')
                    offered = self._class_offered(
                        now,
                        tls,
                        s,
                        class_shared, external
                    ) if restricted else self._offered(now, tls, s, shared, external)
                with self.profile.measure('local_load'):
                    rho = self._load_models[tls](offered)
                timing = variable_interval(
                    rho,
                    loss,
                    self.kappa,
                    vt_minimum,
                    self.maximum,
                    self.step,
                    rho_max=self.rho_max,
                    interval_grid=self.interval_grid
                )
            else:
                timing = fixed_interval(self.decision_interval, self.step)
            ms = self._service_movements[tls]
            # The same receiving link can have different upstream means. Keep
            # shared D raw, then construct both effective states for this movement.
            effective_u = u
            effective_recv = receiving_by_movement
            if mean_scope:
                recv = (receiving_by_movement if receiving_by_movement is not None
                        else {m:downstream.get(m[1],0.) for m in ms})
                effective_u, effective_recv = upstream_mean_state_pair(u,recv,means,ms)
            pc = (PressureContext(ctx,tls,frozenset(ms),readonly(effective_u),readonly(d),readonly(turns),readonly(downstream),
                                  readonly({m:readonly(row) for m,row in turn_rows.items()}) if turn_rows is not None else None,
                                  readonly(effective_recv) if effective_recv is not None else None)
                  if self.pressure_model is not None or self.service_estimator is not None or self.service_modifiers or self.phase_filters else None)
            with self.profile.measure('pressure_calculation'):
                w = (validate_values(self.pressure_model(pc),name='pressure_model',allowed=ms,signed=True)
                     if self.pressure_model is not None else {m: max(0.0, effective_u.get(m, 0.0) - (effective_recv.get(m, 0.0) if effective_recv is not None else downstream.get(m[1], 0.0))) for m in ms})
            for m in ms & self.pressure_alias.keys():
                w[m] = 0.0
            red_times = {m: 0.0 if s.red_since[m] is None else max(0.0, now - s.red_since[m]) for m in ms}
            with self.profile.measure('phase_selection'):
                scoring = None
                if self._restricted.get(tls):
                    # Only affected movements change score; unchanged movements retain exact nominal rates.
                    scoring = []
                    for rs, p in zip(self._permission_phases[tls], s.phases):
                        adjusted = effective_service(rs, class_u, p.service)
                        scoring.append({
                            m: adjusted[m] if m in self._restricted[tls] else r
                            for m, r in p.service.items()
                        })
                head_baseline = scoring if scoring is not None else [p.service for p in s.phases]
                effective_trace = None
                if self.service_model == 'effective':
                    if not s.continuity: self._compile_transitions(s)
                    compiled = self._lane_service.phases[tls][0]
                    if self._feedback is not None:
                        self._feedback.finish(tls,waiting_feedback)
                    scoring, effective_trace = [], []
                    for i,phase in enumerate(s.phases):
                        # One discount only: estimate rate per effective green, then
                        # let select_phase apply the existing switching discount.
                        cont = s.continuity[s.current,i]
                        def green_time(m):
                            return timing.interval if i==s.current or (s.current,i) in s.direct or m in cont else max(0.,timing.interval-sel_loss)
                        rs,tr = corrected_rates(compiled[i],head_baseline[i],heads or {},self._feedback,self._receiving,green_time,
                            class_u=class_u,restricted=self._restricted.get(tls,()),use_feedback=self.discharge_feedback,use_receiving=self.receiving_correction)
                        scoring.append(rs); effective_trace.append(tr)
                elif self._head_service is not None:
                    # Exact head class and connection supersede average class/share scoring.
                    # The nominal matrix remains unchanged for VT load and storage.
                    scoring = self._head_service.rates(tls, heads,
                        head_baseline,
                        class_u=class_u, restricted=self._restricted.get(tls, ()))
                if self.service_estimator is not None or self.service_modifiers:
                    # Service providers change scoring rates, never nominal
                    # physical capacities, clearance or VT's load/storage model.
                    result = []
                    for i,p in enumerate(s.phases):
                        rates = (scoring[i] if scoring is not None else p.service)
                        for provider in ((self.service_estimator,) if self.service_estimator is not None else ()) + self.service_modifiers:
                            sc = ServiceContext(pc,i,p.state,readonly(p.service),readonly(rates),readonly(w),
                                                readonly(self.capacity_model.movement_lane_counts.get(tls,{})))
                            rates = validate_values(provider(sc),name='service provider',allowed=set(p.service))
                        result.append(rates)
                    scoring = result
                physical_scoring = scoring if scoring is not None else [p.service for p in s.phases]
                if self.service_weighting == 'lane-average':
                    counts = self.capacity_model.movement_lane_counts[tls]
                    rates = scoring if scoring is not None else [p.service for p in s.phases]
                    scoring = [{m: r / counts[m] for m, r in rs.items()} for rs in rates]
                service = scoring if scoring is not None else [p.service for p in s.phases]
                demand = ms & active
                serviceable = {m for m in demand if any(rs.get(m, 0) > 0 for rs in service)}
                urgent = {m for m in serviceable if self.max_red_time is not None
                          and s.red_since[m] is not None
                          and red_times[m] >= self.max_red_time - 1e-8}
                if not s.continuity:
                    self._compile_transitions(s)
                continuous = tuple(frozenset(s.phases[i].service) if (s.current,i) in s.direct else s.continuity[s.current,i] for i in range(len(s.phases)))
                phase_pressures = None
                discharge_trace = None
                discharge_candidate_rows = None
                def discharge_candidates(intervals):
                    # Physical, per-lane rate allocations are independent of
                    # lane-average/total scoring normalization. Use candidate
                    # execution horizons, not the selection-loss override.
                    result, details, candidate_rows = [], [], []
                    for i, phase in enumerate(s.phases):
                        interval = self.green.interval(tls,s,i,now,intervals[i],
                            0. if i==s.current or (s.current,i) in s.direct else departure.total)
                        allocations, eligible = self._discharge_allocations(tls,s,i,interval,departure,
                            physical_scoring[i],effective_trace[i] if effective_trace is not None else None,
                            heads,class_u)
                        rows, trace = discharge_rows(sample_by_lane, turn_rows, allocations,
                            self._lane_service.lengths, self.jam_density, self.stop_speed, self.observation=='subset',
                            horizon=interval,allowed_classes=eligible)
                        receiving = movement_receiving(rows,d,raw_upstream,self.pressure_alias)
                        candidate_u, candidate_recv = (upstream_mean_state_pair(u,receiving,means,ms)
                                                        if mean_scope else (u,receiving))
                        result.append({m: max(0., candidate_u.get(m,0.)-candidate_recv.get(m,0.)) for m in ms})
                        details.append({'interval':interval,'mass':trace,'allocations':allocations})
                        candidate_rows.append({m:rows[m] for m in ms if m in rows})
                    return result, details, candidate_rows
                if self._discharge_turning:
                    phase_pressures, discharge_trace, discharge_candidate_rows = discharge_candidates([timing.interval]*len(s.phases))
                select_options = dict(interval=timing.interval, loss=sel_loss, red_times=red_times,
                                      scoring_rates=scoring, urgent_movements=urgent, continuous=continuous)
                if phase_pressures is not None:
                    select_options['phase_pressures'] = phase_pressures
                def positive_pressure(indices):
                    return any((phase_pressures[i] if phase_pressures is not None else w).get(m,0.) > 1e-9
                               for i in indices for m in s.phases[i].service)
                allowed, green_reason = self.green.candidates(tls,s,now)
                if not allowed:
                    raise RuntimeError(f'{tls}: no phase satisfies green constraints')
                if self.pressure_model is not None:
                    select_options['signed_pressure'] = True
                chosen, scores = select_phase(s.phases, w, s.current, eligible_phases=allowed, **select_options)
                if self.phase_filters:
                    for provider in self.phase_filters:
                        fc = PhaseContext(pc,s.current,allowed,tuple(p.state for p in s.phases),scores,timing.interval,
                                          None if s.green_since is None else now-s.green_since,readonly(red_times))
                        requested = tuple(provider(fc))
                        if not requested or any(type(i) is not int or i not in allowed for i in requested):
                            raise ValueError(f'{tls}: phase filter must return a nonempty subset of eligible phases')
                        allowed = tuple(sorted(set(requested)))
                    chosen,scores = select_phase(s.phases,w,s.current,eligible_phases=allowed,**select_options)
                head_fallback = ((self.service_model == 'effective' or (self._head_service is not None and bool(heads.keys() & self._head_service.phases[tls][1]))) and not urgent and
                                 positive_pressure(allowed) and (max(abs(scores[i]) for i in allowed) if self.pressure_model is not None else max(scores[i] for i in allowed)) <= 1e-9)
                if head_fallback:
                    # If every pressure score is zero, first try a phase with
                    # positive estimated service; cycle all only when none exists.
                    candidates_with_service=[i for i in allowed if any(r>1e-12 for r in service[i].values())] if self.service_model=='effective' else []
                    chosen = min(candidates_with_service or allowed,key=lambda i:(i-s.current-1)%len(s.phases))
                elif self.service_model=='effective' and not urgent and not any(r>1e-12 for r in service[chosen].values()) and max(abs(scores[i]) for i in allowed)<=1e-9:
                    candidates_with_service=[i for i in allowed if any(r>1e-12 for r in service[i].values())]
                    if candidates_with_service:
                        chosen=min(candidates_with_service,key=lambda i:(i-s.current-1)%len(s.phases))
                        head_fallback=True
            executed = timing.interval
            storage = None
            storage_diagnostics = {}
            feasible_count = None
            storage_fallback = False
            unconstrained_choice = chosen
            if self.storage_correction:
                candidates = []
                diagnostics = []
                candidate_trace = {}
                with self.profile.measure('storage_correction'):
                    for i, phase in enumerate(s.phases):
                        switching = i != s.current and (s.current,i) not in s.direct
                        shortest = (self.min_green_time if not self.green.active else self.step) + (departure.total if switching else 0.0)
                        # Candidate-specific physical interruption; selection_loss
                        # affects scoring only. In legacy aggregate models use
                        # the minimum loss (conservative for mixed inflows).
                        # If even part of a movement remains available, assume
                        # no storage-discharge loss rather than underpredict inflow.
                        retained = s.retained[s.current,i]
                        losses = {m: phase_loss if switching and m not in retained else 0.0
                                  for m in phase.service if m not in s.background}
                        if self._connection_storage:
                            result = connection_storage_interval(self._lane_service.phases[tls][0][i],self._vt_receiving.spaces,
                                timing.interval,losses,minimum=shortest,grid=self.interval_grid,exclude=s.background,stock=storage_stock)
                            diagnostics.append({'storage_direct_target_lanes':len(self._vt_receiving.lengths),
                                                'storage_direct_tail_lanes':len(self._vt_receiving.tails)})
                            if self.sink.enabled('storage'):
                                candidate_trace[i] = {'mode':'connection','spaces':{k:self._vt_receiving.spaces[k] for k in self._target_lanes[tls]}}
                        elif self._movement_storage is not None:
                            result = self._movement_storage.interval(
                                phase, self._permission_phases.get(tls, ((),) * len(s.phases))[i],
                                timing.interval, losses,
                                step=self.step, minimum=shortest, interval_grid=self.interval_grid,
                                exclude=s.background,
                            )
                            # Keep legacy scalar columns unchanged; detailed
                            # per-candidate trace is streamed separately below.
                            diagnostics.append(dict(self._movement_storage.last_diagnostics))
                            if self.sink.enabled('storage'):
                                candidate_trace[i] = self._movement_storage.last_trace
                        else:
                            aggregate_loss = min(losses.values(), default=0.0)
                            filtered = {m: rate for m, rate in phase.service.items() if m not in s.background}
                            diagnostics.append({})
                            if not filtered:
                                result = StorageDecision(timing.interval, float('inf'), False, False, 0.0)
                            elif tls in self._permission_phases and (
                                any(m in self._restricted.get(tls, ()) for m in filtered)
                                or any(b in self._restricted_receiving for a, b in filtered)
                            ):
                                result = self._permission_storage(tls, s, i, timing, aggregate_loss,
                                                                  shortest, occupancy, lane_occupancy, physical_classes)
                            else:
                                result = storage_interval(Phase(phase.state, filtered), timing.interval,
                                                          aggregate_loss, self.storage_capacities, occupancy,
                                                          factor=self.storage_factor, step=self.step,
                                                          minimum=shortest, interval_grid=self.interval_grid)
                        candidates.append(result)
                feasible = [i for i in allowed if not candidates[i].infeasible]
                feasible_count = len(feasible)
                if self._discharge_turning:
                    phase_pressures, discharge_trace, discharge_candidate_rows = discharge_candidates([c.interval for c in candidates])
                    select_options['phase_pressures'] = phase_pressures
                if feasible:
                    chosen, scores = select_phase(s.phases, w, s.current, eligible_phases=feasible, **select_options)
                    # With positive pressure but no effective score among the feasible
                    # candidates, avoid indefinite hold. Only choose a feasible phase.
                    head_fallback = ((self.service_model == 'effective' or (self._head_service is not None and bool(heads.keys() & self._head_service.phases[tls][1]))) and
                        not any(service[i].get(m,0.) > 0 for i in feasible for m in urgent) and
                        positive_pressure(feasible) and
                        (max(abs(scores[i]) for i in feasible) if self.pressure_model is not None else max(scores[i] for i in feasible)) <= 1e-9)
                    if head_fallback:
                        candidates_with_service=[i for i in feasible if any(r>1e-12 for r in service[i].values())] if self.service_model=='effective' else []
                        chosen = min(candidates_with_service or feasible, key=lambda i:(i-s.current-1)%len(s.phases))
                    elif self.service_model=='effective' and not urgent and not any(r>1e-12 for r in service[chosen].values()) and max(abs(scores[i]) for i in feasible)<=1e-9:
                        candidates_with_service=[i for i in feasible if any(r>1e-12 for r in service[i].values())]
                        if candidates_with_service:
                            chosen=min(candidates_with_service,key=lambda i:(i-s.current-1)%len(s.phases))
                            head_fallback=True
                else:
                    # No feasible phase exists: cyclic escape, not a
                    # false feasibility guarantee. Candidate result is already
                    # the shortest legal grid-aligned interval.
                    chosen = min(allowed,key=lambda i:(i-s.current-1)%len(s.phases))
                    storage_fallback = True
                    head_fallback = False
                    if self._discharge_turning:
                        _, scores = select_phase(s.phases,w,s.current,eligible_phases=allowed,**select_options)
                storage = candidates[chosen]
                storage_diagnostics = diagnostics[chosen]
                executed = storage.interval
            if phase_pressures is not None:
                w = phase_pressures[chosen]
            pre_green_interval = executed
            direct = (s.current,chosen) in s.direct
            action_clearance = Clearance(0.,0.) if chosen==s.current or direct else departure
            executed = self.green.interval(tls,s,chosen,now,executed,action_clearance.total)
            if executed <= 0 or (chosen!=s.current and executed < action_clearance.total+self.step-1e-8):
                raise RuntimeError(f'{tls}: green deadline conflicts with physical clearance')
            switched = chosen != s.current
            # Red priority is evaluated only at scheduled decisions. It does
            # not preempt or shorten fixed/VT frames or account for clearance
            # in advance. The existing physical storage correction still applies.
            s.due = now + executed
            self.decision_count += 1
            if switched: self.phase_change_count += 1
            if self._window_enabled:
                entry = self.diagnostics['control_window']['tls'][tls]
                entry['decisions'] += 1
                if entry['first_decision'] is None: entry['first_decision'] = now
                entry['last_decision'] = now
            # Preserve the old in-memory API unless explicitly disabled; CLI
            # runs without requested outputs need not allocate decision records.
            if self.retain_records or self.sink.accepts('decisions',now,tls):
                record = {
                'time': now,
                'tls': tls,
                'old_phase': s.current,
                'phase': chosen,
                'interval': executed,
                'planned_interval': timing.interval,
                'rho': timing.rho,
                'rho_used': timing.rho_used,
                'slack': None if timing.rho is None else (1 - timing.rho) * executed - loss,
                'planned_slack': timing.slack,
                'capped': timing.capped,
                'score': scores[chosen],
                'pressure': self.pressure,
                'length_weighted': self.length_weighted,
                'vehicle_weighting': self.vehicle_weighting,
                'vehicle_weight_scope': self.vehicle_weight_scope,
                'service_weighting': self.service_weighting,
                'service_model': self.service_model,
                'head_observation': self.head_observation,
                'head_known_lanes': len(heads.keys() & self._head_service.phases[tls][1]) if heads is not None else 0,
                'head_empty_lanes': sum(heads[l] is None for l in heads.keys() & self._head_service.phases[tls][1]) if heads is not None else 0,
                'head_unknown_lanes': len(self._head_service.phases[tls][1] - heads.keys()) if heads is not None else 0,
                'lane_head_fallback': head_fallback,
                'max_red_time': self.max_red_time,
                'max_red_priority': bool(urgent),
                'max_red_urgent_count': len(urgent),
                'max_red_interval_shortened': False,
                'max_demand_red': max((red_times[m] for m in serviceable), default=0.0),
                'observed_demand_red':max((red_times[m] for m in demand),default=0.) if self.max_red_time is not None or self.log_path or self.sink.enabled('decisions') or self.sink.enabled('constraints') else None,
                'zero_pressure': all((abs(v) <= 1e-09 if self.pressure_model is not None else v <= 1e-09 for v in w.values())),
                'longest_red': max(red_times.values(), default=0.0),
                'switching_loss': loss,
                'selection_loss': sel_loss,
                 **({'clearance_mode':'inherit', 'departing_phase_loss':phase_loss,
                     'clearance_yellow':action_clearance.yellow,
                     'clearance_all_red':action_clearance.all_red,
                     'switch_history_count':history_count,
                     'vt_clearance_minimum':vt_minimum if self.timescale=='variable' else None}
                    if s.clearances else {}),
                **({'clearance_scope':'departing','direct_transition':direct,
                    'clearance_yellow':action_clearance.yellow,'clearance_all_red':action_clearance.all_red,
                    'actual_switching_loss':phase_loss if switched and not direct else 0.}
                   if self.clearance_scope == 'departing' else {}),
                'storage_mode': self.storage_mode if self.storage_correction else 'disabled',
                'storage_estimator': self.storage_estimator if isinstance(self.storage_estimator, str) else 'external',
                'storage_turning': self.storage_turning if self._movement_storage is not None else '',
                'storage_limit': None if storage is None else storage.limit,
                'storage_constrained': False if storage is None else storage.constrained,
                'storage_infeasible': False if storage is None else storage.infeasible,
                'storage_excess': 0.0 if storage is None else storage.excess,
                'storage_feasible_phases': feasible_count,
                'storage_fallback': storage_fallback,
                'unconstrained_phase': unconstrained_choice,
                'storage_background_movements': len(s.background) if self.storage_correction else 0,
                **storage_diagnostics,
                **({'green_elapsed':None if s.green_since is None else now-s.green_since,
                    'green_constraint':green_reason,'green_interval_shortened':executed < pre_green_interval-1e-8}
                   if self.green.active else {})
                }
                if self.retain_records: self.records.append(record)
                if self.sink.enabled('decisions'): self.sink.emit('decisions',record,time=now,tls=tls)
            if self.sink.groups:
                if self.sink.accepts('states',now,tls):
                    state_trace = {'upstream':{m:u.get(m,0.) for m in ms},'downstream':{m:d.get(m,0.) for m in d if m[0] in {a[1] for a in ms}},'receiving':{m[1]:downstream.get(m[1],0.) for m in ms}}
                    if turn_rows is not None:
                        recv = receiving_by_movement if discharge_candidate_rows is None else movement_receiving(discharge_candidate_rows[chosen],d,raw_upstream,self.pressure_alias)
                        state_trace['movement_receiving'] = {m:recv.get(m,0.) for m in ms}
                    if mean_scope:
                        recv = (effective_recv if discharge_candidate_rows is None else
                                upstream_mean_state_pair(u,recv,means,ms)[1])
                        state_trace.update(upstream={m:effective_u.get(m,0.) for m in ms},
                            upstream_unweighted={m:u.get(m,0.) for m in ms},
                            upstream_mean_vehicle_weight={m:means.get(m,0.) for m in ms},
                            movement_receiving={m:recv.get(m,0.) for m in ms})
                    self.sink.emit('states',state_trace,time=now,tls=tls)
                if self.sink.accepts('turns',now,tls):
                    turn_trace = {'ratios':{m:r for m,r in turns.items() if m[0] in {a[1] for a in ms}}}
                    if self._new_turning:
                        turn_trace.update(model=self.turning_model,mode=self.turning_mode)
                    if turn_rows is not None:
                        turn_trace.update(
                            movement_ratios={m:turn_rows[m] for m in ms if m in turn_rows},
                            phase_movement_ratios=discharge_candidate_rows,discharge=discharge_trace)
                    self.sink.emit('turns',turn_trace,time=now,tls=tls)
                if self.sink.accepts('pressure',now,tls): self.sink.emit('pressure',{'pressure':w,**({'candidate_pressures':phase_pressures} if phase_pressures is not None else {})},time=now,tls=tls)
                if self.sink.accepts('services',now,tls): self.sink.emit('services',{'nominal':[p.service for p in s.phases],'before_head':head_baseline,'scoring':service,'continuous':continuous,'service_model':self.service_model,'connection_rates':effective_trace,'feedback':self._feedback.audit.get(tls) if self._feedback else None,'receiving_spaces':{k:self._receiving.spaces[k] for k in self._target_lanes[tls]} if self._receiving else None},time=now,tls=tls)
                if self.sink.accepts('phase_scores',now,tls): self.sink.emit('phase_scores',{'scores':scores,'current':s.current,'chosen':chosen,'allowed':allowed,'feasible':feasible if self.storage_correction else allowed,'unconstrained':unconstrained_choice,'head_fallback':head_fallback,'storage_fallback':storage_fallback},time=now,tls=tls)
                if self.sink.accepts('heads',now,tls): self.sink.emit('heads',{'mode':self.head_observation,'heads':{l:heads[l] for l in self._head_service.phases[tls][1] if l in heads} if heads is not None else None},time=now,tls=tls)
                if self.sink.accepts('load',now,tls): self.sink.emit('load',{'enabled':self.timescale=='variable','offered':offered if self.timescale=='variable' else None,'timing':timing},time=now,tls=tls)
                if self.sink.accepts('storage',now,tls): self.sink.emit('storage',{'enabled':self.storage_correction,'candidates':candidates if self.storage_correction else None,'candidate_details':diagnostics if self.storage_correction else None,'candidate_trace':candidate_trace if self.storage_correction else None,'chosen':chosen,'spaces':{k:self._vt_receiving.spaces[k] for k in self._target_lanes[tls]} if self._vt_receiving is not None else self._movement_storage.spaces if self._movement_storage is not None else None,'tail_lanes':self._vt_receiving.tails.keys() & self._target_lanes[tls] if self._vt_receiving is not None else self._movement_storage.tail_lanes if self._movement_storage is not None else None,'queue_tails':{k:v for k,v in self._vt_receiving.tails.items() if k in self._target_lanes[tls]} if self._vt_receiving is not None else self._movement_storage.tails if self._movement_storage is not None else None,'direct_tail_lanes':self._movement_storage.direct_tail_lanes if self._movement_storage is not None else None,'occupancy':occupancy if self.storage_correction and self._movement_storage is None and not self._connection_storage else None},time=now,tls=tls)
                if self.sink.accepts('constraints',now,tls): self.sink.emit('constraints',{'green_elapsed':None if s.green_since is None else now-s.green_since,'green_reason':green_reason,'allowed':allowed,'red_times':red_times,'demand':demand,'urgent':urgent,'max_demand_red':max((red_times[m] for m in demand),default=0.),'executed_interval':executed,'before_green':pre_green_interval,'storage_fallback':storage_fallback},time=now,tls=tls)

            if switched:
                if direct:
                    if s.clearances:
                        s.switch_history.complete(now, None)  # zero-loss phase change
                    s.current, s.pending = chosen, None
                    s.stage, s.stage_end, s.green_since = 'green', now, now
                    self._apply(tls,s,s.phases[chosen].state,now,s.phases[chosen].service)
                else:
                    transition = s.transition_states[s.current,chosen][0]
                    self._apply(tls, s, transition, now, self._served_during(s, transition))
                    s.pending, s.stage, s.stage_end = (chosen, 'yellow', now + departure.yellow)

    def signal_status(self, tls=None):
        """Read immutable controller status for Python co-simulation.

        Next decision is a review time, not a promise of the next green.
        The caller must not independently write the same controlled signal.
        """
        if self.api is None:
            raise RuntimeError('Initialize controller first')
        def status(t,s):
            if self._window_enabled and self._native_signals[t].status != 'active':
                native = self._native_signals[t]
                raw = native.last_native_state if self._closed else self.api.trafficlight.getRedYellowGreenState(t)
                state = native.normalize(raw)
                phases = tuple(p.state for p in s.phases)
                return SignalStatus(t,self._last_update_time,phases.index(state) if state in phases else -1,
                                    None,'native',raw,None,float('inf'),None)
            return SignalStatus(t,self._last_update_time,s.current,s.pending,s.stage,
                                s.deployed_state or s.phases[s.current].state,
                                s.stage_end if s.pending is not None else None,s.due,s.green_since)
        return status(tls,self.signals[tls]) if tls is not None else readonly({t:status(t,s) for t,s in self.signals.items()})

    def _write_records(self):
        if self.log_path and self.records:
            path=Path(self.log_path); path.parent.mkdir(parents=True,exist_ok=True)
            with path.open('w',newline='',encoding='utf-8') as f:
                writer=csv.DictWriter(f,fieldnames=list(self.records[0]))
                writer.writeheader(); writer.writerows(self.records)

    def _write_profile(self,completed):
        if 'profile' in self.sink.groups and not self._diagnostic_preflight: return
        self.profile.count('lp_solves',sum(m.solves for m in self._load_models.values()))
        self.profile.count('load_cache_hits',sum(m.hits for m in self._load_models.values()))
        cache_info=getattr(getattr(self.observer,'_route_movement',None),'cache_info',None)
        if cache_info:
            info=cache_info(); self.profile.count('route_cache_hits',info.hits); self.profile.count('route_cache_misses',info.misses)
        self.profile.write(completed=completed,backend=self.backend,optimization='optimized',
                           reader_requested=self.reader_mode,
                           reader_used=self.observer.reader.mode if self.observer.reader is not None else None,
                           decisions=self.decision_count,
                           **({'control_window':self.diagnostics.get('control_window')} if getattr(self,'_window_enabled',False) else {}))

    def _finalize_control_window(self):
        # Do not force signal writes when the simulator/caller stops early.
        if self.api is None or not getattr(self,'_window_enabled',False) or self._window_end is None:
            return
        for tls,native in self._native_signals.items():
            if native.status in ('waiting','active'):
                self._window_event(tls,'window_incomplete',self._last_update_time,
                                   reason='simulation_or_controller_stopped_before_release')

    def summary(self):
        """Return counts for the current run: controlled signals, decisions and phase changes.

        Times are simulation seconds; start_time is the initialization time and
        end_time the last update. Values are None before initialize().
        """
        return {
            'traffic_lights': len(self.signals),
            'decisions': self.decision_count,
            'phase_changes': self.phase_change_count,
            'start_time': getattr(self, '_window_origin', None),
            'end_time': self._last_update_time,
        }

    def close(self, *, completed=True):
        """Finalize outputs; never closes caller's SUMO or forces a hard release.

        For a scheduled end, keep updating until the native program is restored.
        """
        if self._closed: return
        self._closed=True
        try:
            self._finalize_control_window()
            self.sink.close()
            self._write_records()
        finally:
            self._write_profile(completed)

    def run(self, *, end_time=None, sumo_args=(), gui=False, gui_delay=0, control_start=0., control_end=None):
        """Start SUMO, apply the controller and close the connection on exit.

        end_time is an optional absolute simulation time in seconds. sumo_args
        contains additional SUMO command-line arguments. Return the decision
        records; optional CSV and profiling output is written on exit.
        gui=True starts sumo-gui automatically and closes it on termination.
        gui_delay controls display pacing in milliseconds per step (TraCI only).
        control_start/control_end are relative to the initial SUMO time;
        defaults preserve the original full-run controller behavior. Scheduled
        windows use state-preserving native takeovers and releases.
        """
        if self.sumocfg is None:
            raise ValueError('sumocfg is required for run()')
        control_start, control_end = validate_window(control_start,control_end)
        sumo_args = tuple(sumo_args)
        self._run_metadata = {'end_time':end_time,'sumo_args':sumo_args,'gui':gui,'gui_delay':gui_delay}
        if control_start != 0. or control_end is not None:
            self._run_metadata.update(control_start=control_start,control_end=control_end)
        binary, args = simulation_command(self.binary, gui=gui, gui_delay=gui_delay,
                                          backend=self.backend, sumo_args=sumo_args)
        if self.timescale == 'variable':
            importlib.import_module('scipy.optimize')
        api = import_backend(self.backend)
        self._owns_run = True
        with self.profile.measure('startup'):
            api.start([binary, '-c', str(self.sumocfg), '--seed', str(self.seed), *args])
        completed = False
        try:
            with self.profile.measure('initialization'):
                if control_start != 0. or control_end is not None:
                    self.initialize(api,control_start=control_start,control_end=control_end)
                else:
                    self.initialize(api)
            with self.profile.measure('simulation_loop'):
                while api.simulation.getMinExpectedNumber() > 0:
                    now = api.simulation.getTime()
                    if end_time is not None and now >= end_time:
                        break
                    with self.profile.measure('controller_update'):
                        self.update(now=now)
                    with self.profile.measure('simulation_step'):
                        api.simulationStep()
            completed = True
        finally:
            try:
                self._finalize_control_window()
                self.sink.close()
                with self.profile.measure('logging'):
                    self._write_records()
            finally:
                try:
                    with self.profile.measure('close'):
                        api.close()
                finally:
                    self._closed=True
                    self._write_profile(completed)
        return self.records
