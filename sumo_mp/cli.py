import argparse
import json
import sys
import time

from . import __version__
from .weights import DEFAULT_VEHICLE_CLASSES
from .controller import MPController
from .diagnostics import DiagnosticOptions, GROUPS
from .config import load_experiment_config
from .core import METHODS, LEGACY_METHODS, normalize_pressure
from .capacity import load_capacity_config
from .network import LogicalNetworkBuilder, net_from_config
from .preflight import explain, format_summary, preflight, require_file, split_sumo_args

SUMO_ARGS_EPILOG = (
    'Arguments after a standalone -- are passed to SUMO unchanged, for example: '
    'sumo-mp scenario.sumocfg --pressure q -- --tripinfo-output trips.xml'
)


def build_parser():
    """Return the sumo-mp argument parser."""
    parser = argparse.ArgumentParser(
        prog='sumo-mp',
        description='SUMO Max-Pressure traffic signal controller',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
        epilog=SUMO_ARGS_EPILOG,
    )
    parser.add_argument('--version', action='version', version=f'SUMO-MP {__version__}')
    parser.add_argument('sumocfg', nargs='?', help='SUMO configuration file (.sumocfg).')
    parser.add_argument('--config', help='Run a data-only JSON experiment configuration (use alone).')

    group = parser.add_argument_group('Simulation')
    group.add_argument(
        '--backend',
        choices=['traci', 'libtraci', 'libsumo'],
        default='traci',
        help='Simulator interface: TraCI (Python client), libtraci (SUMO\'s C++ TraCI client from '
             '$SUMO_HOME/tools; separate SUMO process, faster) or libsumo (in-process, fastest, no GUI).',
    )
    group.add_argument('--binary', default='sumo', help='SUMO executable name or path.')
    group.add_argument('--gui', action='store_true', help='Open SUMO-GUI, start automatically and close on exit (TraCI only).')
    group.add_argument('--gui-delay', type=float, default=0, help='GUI delay in milliseconds per simulation step.')
    group.add_argument('--seed', type=int, default=0, help='SUMO random seed.')
    group.add_argument('--end-time', type=float, help='Stop at this absolute simulation time in seconds.')
    group.add_argument('--control-start', type=float, default=0., help='Requested MP start, seconds relative to simulation start; soft takeover.')
    group.add_argument('--control-end', type=float, help='Requested MP end, seconds relative to simulation start; soft release after current frame.')
    group.add_argument(
        '--tls',
        action='append',
        help='Traffic light ID to control; repeat to select multiple signals (default: all).',
    )
    group.add_argument(
        '--initial-phase',
        choices=['strict', 'first-green'],
        default='strict',
        help='Require an approved starting green, or select the first green at an empty time-zero start.',
    )
    group.add_argument(
        '--reader',
        choices=['auto', 'direct', 'subscription'],
        default='auto',
        help='Automatic reader selection, direct getters or batched vehicle subscriptions.',
    )

    group = parser.add_argument_group('Pressure and observation')
    group.add_argument(
        '--pressure',
        choices=METHODS + LEGACY_METHODS,
        metavar='{q,q-halt,pw,cv-mp}',
        default='cv-mp',
        help=(
            'Movement pressure: q (vehicle count), q-halt (stopped vehicles), '
            'pw (position-weighted) or cv-mp (elapsed/free-flow time). Legacy cv and q-density are accepted.'
        ),
    )
    group.add_argument('--length-weighted', action=argparse.BooleanOptionalAction, default=None,
                       help='Divide Q/Halt-Q per-vehicle weights by effective observation length (full logical link by default, metres). Only for q or q-halt.')
    group.add_argument('--observation-length', type=float, help='Maximum upstream/downstream pressure observation length (m); default full logical links.')
    group.add_argument('--upstream-observation-length', type=float, help='Maximum upstream pressure observation length from the logical-link end (m); overrides common length.')
    group.add_argument('--downstream-observation-length', type=float, help='Maximum downstream pressure observation length from the logical-link start (m); overrides common length.')
    group.add_argument('--stop-speed', type=float, default=0.1, help='Halt-Q speed threshold in m/s.')
    group.add_argument(
        '--observation',
        choices=['all', 'subset', 'cv'],
        metavar='{all,subset}',
        help='Use all vehicles or only the specified vehicle type IDs. Omit for automatic scope selection. Legacy cv is an alias for subset.',
    )
    group.add_argument('--vehicle-type', action='append', help='Exact observed SUMO vehicle type ID; repeat for multiple types.')
    group.add_argument('--turning-model', choices=['link','movement'], default='link', help='Turning probability structure.')
    group.add_argument('--turning-mode', choices=['historical','instantaneous','discharge'], default='historical', help='Turning estimator; discharge requires movement.')
    group.add_argument(
        '--turning-window',
        type=float,
        default=300,
        help='Rolling turning-probability window in seconds.',
    )
    group.add_argument(
        '--right-turn-mode',
        choices=['movement_separate', 'approach_aggregate'],
        default='movement_separate',
        help='Keep right-turn movement states separate, or aggregate eligible states by approach.',
    )

    group = parser.add_argument_group('Decision timing')
    group.add_argument(
        '--timescale',
        choices=['fixed', 'variable'],
        default='fixed',
        help='Fixed decision intervals or variable VT-MP intervals.',
    )
    group.add_argument('--interval', type=float, default=15, help='Fixed decision interval in seconds.')
    group.add_argument('--min-interval', type=float, default=5, help='Minimum planned VT decision interval in seconds.')
    group.add_argument(
        '--max-interval',
        type=float,
        default=60,
        help='Maximum planned VT decision interval in seconds.',
    )
    group.add_argument(
        '--interval-grid',
        type=float,
        default=1,
        help='VT interval grid in seconds; planned intervals round up, receiving-space limits round down.',
    )
    group.add_argument(
        '--switching-loss',
        type=float,
        help='Equivalent service loss per phase change in seconds; omit for max(0, yellow + all-red - 0.5).',
    )
    group.add_argument(
        '--selection-loss',
        type=float,
        help='Optional equivalent service loss for interrupted movements in phase scoring, in seconds.',
    )
    group.add_argument('--kappa', type=float, default=1.6, help='VT scaling factor, greater than 1 and at most 2.')
    group.add_argument(
        '--rho-max',
        type=float,
        default=0.9,
        help='Upper load bound used in the VT interval formula (raw load is still reported).',
    )
    group.add_argument('--clearance-mode', choices=['fixed','inherit'], default='fixed', help='Fixed clearance or nominal durations inherited from each native departing phase.')
    group.add_argument('--clearance-scope', choices=['departing','intersection'], default='departing', help='Preserve overlapping green permissions or use legacy intersection-wide clearance.')
    group.add_argument('--yellow', type=float, default=3, help='Physical yellow clearance duration in seconds.')
    group.add_argument('--all-red', type=float, default=1, help='Physical red-clearance duration in seconds; whole-intersection red with intersection scope.')
    group.add_argument('--min-green-time', type=float, default=1, help='Minimum continuous phase green (seconds); default preserves legacy initialization.')
    group.add_argument('--max-green-time', type=float, help='Maximum continuous phase green (seconds); omitted disables.')
    group.add_argument('--phase-green-limits', type=json.loads, help='JSON map TLS -> phase index -> {min,max}; indices are compiled candidate indices.')
    group.add_argument('--constraint-policy', choices=['decision','strict-green'], default='decision', help='Check limits at normal decisions or insert a decision at the max-green deadline.')

    group = parser.add_argument_group('Load and receiving space')
    group.add_argument('--flow-window', type=float, default=300, help='Rolling arrival-rate window in seconds.')
    group.add_argument(
        '--load-estimator',
        choices=['auto', 'all', 'subset', 'cv'],
        metavar='{auto,all,subset}',
        default='auto',
        help='Auto follows pressure observation. Subset-only VT cannot use full-vehicle arrivals. Legacy cv is accepted.',
    )
    group.add_argument(
        '--sample-penetration',
        type=float,
        help='Known representative sample fraction in (0, 1] for arrival-rate estimation (legacy --cv-penetration accepted).',
    )
    group.add_argument('--cv-penetration', type=float, help=argparse.SUPPRESS)
    group.add_argument(
        '--no-storage-correction',
        action='store_true',
        help='Disable the VT downstream receiving-space correction.',
    )
    group.add_argument('--storage-mode', choices=['auto', 'connection', 'movement', 'link'], default='auto',
                       help='auto: direct target-lane queue tails, unless legacy aggregate overrides are supplied.')
    group.add_argument('--storage-turning', choices=['route-intent', 'rolling'], default='route-intent',
                       help='Movement storage: current route sample, or rolling downstream turn proportions.')
    group.add_argument(
        '--storage-factor',
        type=float,
        default=0.9,
        help='Usable fraction of nominal receiving storage (effective scoring and VT).',
    )
    group.add_argument(
        '--jam-density',
        type=float,
        default=0.15,
        help='Nominal jam density in vehicles per metre of eligible lane.',
    )
    group.add_argument(
        '--storage-estimator',
        choices=['all', 'subset', 'cv'],
        metavar='{all,subset}',
        default=None,
        help='Storage observations: all or subset. Omit to follow the observation scope. Legacy cv is accepted.',
    )
    group.add_argument(
        '--storage-sample-penetration',
        type=float,
        help='Known representative sample fraction for legacy link occupancy only; queue tails do not require penetration (legacy --storage-cv-penetration accepted).',
    )
    group.add_argument('--storage-cv-penetration', type=float, help=argparse.SUPPRESS)

    group = parser.add_argument_group('Topology and service capacity')
    group.add_argument(
        '--topology',
        choices=['auto', 'edge'],
        default='auto',
        help='Automatically compile logical links, or use physical edges directly.',
    )
    group.add_argument('--net-file', help='Explicit network XML path; must match the network used by SUMO.')
    group.add_argument(
        '--vehicle-class',
        action='append',
        help='Restrict the modeled vehicle classes; repeat for multiple classes (default: all vehicular classes).',
    )
    group.add_argument(
        '--no-channelized',
        action='store_true',
        help='Disable automatic channelized near-side turn side-port recognition.',
    )
    group.add_argument('--min-logical-link-length', type=float, default=25.0, help='Extend short signal-adjacent logical links along an unambiguous main road; 0 disables.')
    group.add_argument('--short-signal-lane-warning-length', type=float, default=5.0, help='Warn for shorter physical signal approach lanes; 0 disables.')
    group.add_argument('--max-red-time', type=float, default=None, help='Demand-aware red priority at normal decisions (seconds); omitted disables. Never shortens intervals.')
    group.add_argument('--service-weighting', choices=('total', 'lane-average'), default='total',
                       help='Phase scoring only: total rate or rate divided by fixed physical movement lane count.')
    group.add_argument('--service-model', choices=('auto','nominal','head-adjusted','effective'), default='auto', help='Auto: Q/Halt-Q nominal; PW/CV-MP effective. Explicit modes support ablations.')
    group.add_argument('--no-discharge-feedback', action='store_true', help='Disable observed-discharge component of effective service.')
    group.add_argument('--no-receiving-correction', action='store_true', help='Disable receiving-space component of effective service.')
    group.add_argument('--feedback-recovery-intervals', type=int, default=2,
                       help='Decisions after which an observed discharge rate is fully forgotten; recovery to nominal is linear.')
    group.add_argument('--feedback-min-green', type=float, default=3.,
                       help='Minimum green seconds in a decision window for a valid discharge-feedback sample.')
    group.add_argument('--feedback-min-waiting-cv', type=int, default=2,
                       help='Subset observation: minimum stopped sampled vehicles at both ends of a feedback window.')
    group.add_argument('--head-observation', choices=('auto', 'none', 'all', 'subset', 'cv'), metavar='{auto,none,all,subset}', default='auto',
                       help='Head component of effective/head-adjusted scoring: auto follows observation; none disables head only; subset uses credible stopped selected vehicles.')
    group.add_argument('--head-distance', type=float, default=3.0, help='Maximum observed vehicle front-to-stop-line distance for credible head observation (m).')
    group.add_argument('--capacity-config', help='Read nominal lane/movement capacity calibration from JSON.')
    group.add_argument(
        '--saturation-flow',
        type=float,
        help='Nominal saturation flow per lane in vehicles/hour; overrides the JSON global value.',
    )

    group = parser.add_argument_group('Passenger and transit weighting')
    group.add_argument(
        '--vehicle-weighting',
        choices=['none', 'passengers'],
        default='none',
        help='Unweighted pressure or passenger-weighted pressure.',
    )
    group.add_argument(
        '--vehicle-weight-scope',
        choices=['both', 'upstream', 'upstream-mean'],
        default='both',
        help='Individual weights on both sides or upstream only; upstream-mean shares the eligible upstream mean on both sides.',
    )
    group.add_argument(
        '--vehicle-class-weights',
        type=json.loads,
        help='JSON mapping of vehicle classes to fallback passenger weights.',
    )
    group.add_argument(
        '--vehicle-type-weights',
        type=json.loads,
        help='JSON mapping of exact vehicle type IDs to fallback passenger weights.',
    )
    group.add_argument('--vehicle-fixed-class-weights', type=json.loads,
                       help='JSON mapping of fixed class occupancy weights.')
    group.add_argument('--vehicle-fixed-type-weights', type=json.loads,
                       help='JSON mapping of fixed type occupancy weights.')
    group.add_argument('--vehicle-minimum-class-weights', type=json.loads,
                       help='JSON mapping of minimum class occupancy weights.')
    group.add_argument('--vehicle-minimum-type-weights', type=json.loads,
                       help='JSON mapping of minimum type occupancy weights.')
    group.add_argument('--vehicle-unknown-weight', type=float, default=1.0,
                       help='Fallback weight for vehicles with unknown occupancy and no type/class entry.')
    group.add_argument(
        '--zero-person-count-is-known',
        action='store_true',
        help='Treat reported zero onboard persons as genuine zero weight.',
    )
    group.add_argument(
        '--no-transit-stop-aware',
        action='store_true',
        help='Include transit vehicles before they complete scheduled platform stops on the current link.',
    )
    group.add_argument(
        '--transit-stop-class',
        action='append',
        help='Vehicle class subject to platform-stop eligibility; repeat for multiple classes (default: bus, tram).',
    )

    group.add_argument('--transit-eligibility', choices=['after-stop'],
                       help='Opt into upstream transit eligibility; default distance is decision-horizon.')
    group.add_argument('--transit-distance-mode', choices=['none','fixed','decision-horizon'],
                       help='Opt into transit distance gating; none disables distance.')
    group.add_argument('--transit-max-distance', type=float, help='Fixed distance threshold in metres.')
    group.add_argument('--transit-distance-factor', type=float,
                       help='Multiplier of lane speed times transit lookahead; 1 if omitted. Giving it opts into transit eligibility.')
    group.add_argument('--transit-departure-lead-time', type=float,
                       help='Optional estimated seconds before final relevant platform departure; 0 if omitted. Giving it opts into transit eligibility.')
    group.add_argument('--transit-lookahead-seconds', type=float,
                       help='Fixed transit lookahead seconds; defaults to nominal decision interval, also for VT.')

    group = parser.add_argument_group('Reports')
    group.add_argument('--topology-report', help='Write the logical network as JSON to this path.')
    group.add_argument('--capacity-report', help='Write lane, movement and vehicle-class service CSV reports.')
    group.add_argument('--log', help='Opt-in legacy decision CSV; omitted writes no CSV.')
    group.add_argument('--diagnostics-dir', help='Directory for selected streamed diagnostics.')
    group.add_argument('--diagnostic', action='append', choices=(*GROUPS,'all'), help='Repeat to enable named diagnostic groups; all enables every group.')
    group.add_argument('--diagnostic-tls', action='append', help='Limit decision diagnostics to selected TLS; repeat.')
    group.add_argument('--diagnostic-start', type=float, help='Start diagnostic time (seconds).')
    group.add_argument('--diagnostic-end', type=float, help='End diagnostic time (seconds).')
    group.add_argument('--diagnostic-every', type=float, default=0, help='Minimum simulation seconds between records per group/TLS; signal events are never subsampled.')
    group.add_argument('--diagnostic-uncompressed', action='store_true', help='Use plain JSON Lines rather than gzip.')
    group.add_argument(
        '--profile',
        nargs='?',
        const='mp_profile.json',
        help='Write wall-clock timings and operation counts to JSON (path when no argument is given: mp_profile.json).',
    )

    group = parser.add_argument_group('Command line')
    group.add_argument('--quiet', action='store_true', help='Do not print the run summary.')
    group.add_argument('--traceback', action='store_true', help='Show the full Python traceback for errors.')
    return parser


def main(argv=None):
    """Run the traffic signal controller using command-line options."""
    argv, sumo_args = split_sumo_args(sys.argv[1:] if argv is None else argv)
    parser = build_parser()
    args = parser.parse_args(argv)
    started = time.perf_counter()
    try:
        controller = _run(parser, args, argv, sumo_args)
    except KeyboardInterrupt:
        print('sumo-mp: interrupted', file=sys.stderr)
        sys.exit(130)
    except Exception as exc:
        _fail(exc, args.traceback, parser.prog)
    if controller is not None and not args.quiet:
        for line in format_summary(controller.summary(), time.perf_counter() - started):
            print(line)


def _fail(exc, show_traceback, prog):
    """Print a one-line error with a hint; re-raise unexpected errors."""
    explained = None if show_traceback else explain(exc)
    if explained is None:
        raise exc
    message, hint, code = explained
    print(f'{prog}: error: {message}', file=sys.stderr)
    if hint:
        print(f'{prog}: hint: {hint}', file=sys.stderr)
    print(f'{prog}: run with --traceback for details', file=sys.stderr)
    sys.exit(code)


def _run(parser, args, argv, sumo_args):
    if args.config is not None:
        rest = [a for a in argv if a not in ('--quiet', '--traceback')]
        if not (len(rest)==2 and rest[0]=='--config' or len(rest)==1 and rest[0].startswith('--config=')):
            parser.error('--config must be used alone; put parameters in the JSON file')
        require_file(args.config, 'Experiment configuration')
        try:
            kw,run=load_experiment_config(args.config)
            kw.setdefault('retain_records',bool(kw.get('log_path')))
        except (ValueError,TypeError,OSError) as exc:
            parser.error(str(exc))
        binary = preflight(sumocfg=kw['sumocfg'], backend=kw.get('backend', 'traci'), binary=kw.get('binary', 'sumo'),
                           gui=run.get('gui', False), timescale=kw.get('timescale', 'fixed'), net_file=kw.get('net_file'))
        if binary != kw.get('binary', 'sumo'):
            kw['binary'] = binary
        try:
            controller=MPController(**kw)
        except (ValueError,TypeError,OSError) as exc:
            parser.error(str(exc))
        if sumo_args:
            run['sumo_args'] = [*run.get('sumo_args', ()), *sumo_args]
        controller.run(**run)
        return controller
    if args.sumocfg is None: parser.error('sumocfg or --config is required')
    binary = preflight(sumocfg=args.sumocfg, backend=args.backend, binary=args.binary, gui=args.gui,
                       timescale=args.timescale, net_file=args.net_file)
    try:
        pressure, length_weighted = normalize_pressure(args.pressure, args.length_weighted)
    except (ValueError, TypeError) as exc:
        parser.error(str(exc))
    capacity = load_capacity_config(args.capacity_config) if args.capacity_config else {}
    if args.saturation_flow is not None:
        capacity['saturation_flow'] = args.saturation_flow
    if args.diagnostic and not args.diagnostics_dir:
        parser.error('--diagnostic requires --diagnostics-dir')
    if args.diagnostics_dir and not args.diagnostic:
        parser.error('--diagnostics-dir requires at least one --diagnostic (or all)')
    diagnostic_options = (DiagnosticOptions(args.diagnostics_dir, 'all' if 'all' in args.diagnostic else tuple(args.diagnostic),
                            tls_ids=None if args.diagnostic_tls is None else tuple(args.diagnostic_tls), start=args.diagnostic_start,
                            end=args.diagnostic_end,every=args.diagnostic_every,compress=not args.diagnostic_uncompressed)
                          if args.diagnostic else None)
    controller = MPController(
        args.sumocfg,
        pressure=pressure,
        length_weighted=length_weighted,
        observation_length=args.observation_length,
        upstream_observation_length=args.upstream_observation_length,
        downstream_observation_length=args.downstream_observation_length,
        stop_speed=args.stop_speed,
        timescale=args.timescale,
        decision_interval=args.interval,
        min_interval=args.min_interval,
        max_interval=args.max_interval,
        switching_loss=args.switching_loss,
        kappa=args.kappa,
        yellow_time=args.yellow,
        all_red_time=args.all_red,
        clearance_mode=args.clearance_mode,
        clearance_scope=args.clearance_scope,
        vehicle_types=args.vehicle_type,
        observation=args.observation,
        flow_window=args.flow_window,
        turning_window=args.turning_window,
        turning_model=args.turning_model,
        turning_mode=args.turning_mode,
        load_estimator=args.load_estimator,
        sample_penetration=args.sample_penetration,
        cv_penetration=args.cv_penetration,
        rho_max=args.rho_max,
        interval_grid=args.interval_grid,
        selection_loss=args.selection_loss,
        service_weighting=args.service_weighting,
        service_model=args.service_model,
        discharge_feedback=not args.no_discharge_feedback,
        receiving_correction=not args.no_receiving_correction,
        feedback_recovery_intervals=args.feedback_recovery_intervals,
        feedback_min_green=args.feedback_min_green,
        feedback_min_waiting_cv=args.feedback_min_waiting_cv,
        head_observation=args.head_observation,
        head_distance=args.head_distance,
        max_red_time=args.max_red_time,
        min_green_time=args.min_green_time,
        max_green_time=args.max_green_time,
        phase_green_limits=args.phase_green_limits,
        constraint_policy=args.constraint_policy,
        diagnostic_options=diagnostic_options,
        retain_records=bool(args.log),
        storage_correction=False if args.no_storage_correction else None,
        storage_mode=args.storage_mode,
        storage_turning=args.storage_turning,
        storage_factor=args.storage_factor,
        jam_density=args.jam_density,
        storage_estimator=args.storage_estimator,
        storage_sample_penetration=args.storage_sample_penetration,
        storage_cv_penetration=args.storage_cv_penetration,
        topology=args.topology,
        net_file=args.net_file,
        vehicle_classes=args.vehicle_class or DEFAULT_VEHICLE_CLASSES,
        channelized=not args.no_channelized,
        min_logical_link_length=args.min_logical_link_length,
        short_signal_lane_warning_length=args.short_signal_lane_warning_length,
        right_turn_mode=args.right_turn_mode,
        topology_report=args.topology_report,
        tls_ids=args.tls,
        initial_phase=args.initial_phase,
        backend=args.backend,
        binary=binary,
        seed=args.seed,
        log_path=args.log,
        capacity_report=args.capacity_report,
        vehicle_weighting=args.vehicle_weighting,
        vehicle_weight_scope=args.vehicle_weight_scope,
        vehicle_class_weights=args.vehicle_class_weights,
        vehicle_type_weights=args.vehicle_type_weights,
        zero_person_count_is_known=args.zero_person_count_is_known,
        vehicle_fixed_class_weights=args.vehicle_fixed_class_weights,
        vehicle_fixed_type_weights=args.vehicle_fixed_type_weights,
        vehicle_minimum_class_weights=args.vehicle_minimum_class_weights,
        vehicle_minimum_type_weights=args.vehicle_minimum_type_weights,
        vehicle_unknown_weight=args.vehicle_unknown_weight,
        transit_stop_aware=not args.no_transit_stop_aware,
        transit_stop_classes=args.transit_stop_class or ('bus', 'tram'),
        transit_eligibility=args.transit_eligibility,
        transit_distance_mode=args.transit_distance_mode,
        transit_max_distance=args.transit_max_distance,
        transit_distance_factor=args.transit_distance_factor,
        transit_departure_lead_time=args.transit_departure_lead_time,
        transit_lookahead_seconds=args.transit_lookahead_seconds,
        reader_mode=args.reader,
        profile_path=args.profile,
        **capacity
    )
    controller.run(end_time=args.end_time, sumo_args=sumo_args, gui=args.gui, gui_delay=args.gui_delay,
                   control_start=args.control_start, control_end=args.control_end)
    return controller


def topology_main(argv=None):
    """Inspect a SUMO network and write its logical topology without starting a simulation."""
    parser = argparse.ArgumentParser(
        prog='sumo-mp-topology',
        description='Build and inspect logical topology without starting SUMO',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument('--version', action='version', version=f'SUMO-MP {__version__}')
    parser.add_argument('network', help='SUMO .net.xml[.gz] or .sumocfg')
    parser.add_argument('--output', default='logical_network.json', help='Output JSON path.')
    parser.add_argument(
        '--vehicle-class',
        action='append',
        help='Optional vehicle-class restriction (repeatable); default: all'
    )
    parser.add_argument('--no-channelized', action='store_true', help='Disable channelized near-side turn recognition.')
    parser.add_argument('--min-logical-link-length', type=float, default=25.0)
    parser.add_argument('--short-signal-lane-warning-length', type=float, default=5.0)
    parser.add_argument('--approach-limit', type=float, default=180.0, help='Maximum approach trace length in metres.')
    parser.add_argument('--bypass-limit', type=float, default=300.0, help='Maximum bypass path length in metres.')
    parser.add_argument('--traceback', action='store_true', help='Show the full Python traceback for errors.')
    args = parser.parse_args(argv)
    try:
        _topology(args)
    except Exception as exc:
        _fail(exc, args.traceback, parser.prog)


def _topology(args):
    require_file(args.network, 'Network or configuration')
    path = net_from_config(args.network) if args.network.endswith('.sumocfg') else args.network
    require_file(path, 'Network file')
    n = LogicalNetworkBuilder(
        path,
        vehicle_classes=args.vehicle_class or DEFAULT_VEHICLE_CLASSES,
        channelized=not args.no_channelized,
        min_logical_link_length=args.min_logical_link_length,
        short_signal_lane_warning_length=args.short_signal_lane_warning_length,
        approach_limit=args.approach_limit,
        bypass_limit=args.bypass_limit
    ).build()
    n.write_report(args.output)
    LogicalNetworkBuilder.warn_quality(n)
    print(
        f'{len(n.edges)} physical edges -> {len(n.links)} logical links; '
        f'{len(n.bypasses)} channelized bypasses; report: {args.output}'
    )
if __name__ == '__main__':
    main()
