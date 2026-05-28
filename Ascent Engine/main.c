#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <time.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#ifndef M_PI_2
#define M_PI_2 (M_PI / 2.0)
#endif

const double G0 = 9.80665;
const double COST_PER_KG_PROP = 5.0;
const double COST_PER_KG_DRY = 1200.0;
const double COST_PER_ENGINE = 500000.0;
const double COST_STAGE_INTEGRATION = 75000.0;
const double MAX_G = 5.0; 
const double MIN_TWR_DECOLLO = 1.20;
const double DELTA_V_MARGIN = 1.05;
const double DEFAULT_LOSSES = 2000.0; // Estimated average losses (m/s) for Earth launch
const double EARTH_RADIUS = 6371000.0;
const double RHO_SEA_LEVEL = 1.225;
const double ATM_SCALE_HEIGHT = 8500.0;
const double DYNAMIC_PRESSURE_LIMIT = 50000.0;
const double DEFAULT_CDA_EQ = 8.0;
const double DEFAULT_STEP_TIME = 0.25;
const int MAX_STAGES = 5;
const double PASSO_DV = 50.0;
const double LOSSES_CONVERGENCE = 50.0;
const int MAX_LOSSES_ITER = 3;
const size_t INPUT_BUFFER_SIZE = 256;
const double STRUCTURAL_MASS_MARGIN = 1.15;
enum { MAX_STAGES_ARR = 5 };

typedef struct {
    double isp;
    double epsilon;
    double thrust; 
    double reliability;
} Engine;

typedef struct {
    int stages;
    double launch_mass;
    double total_cost;
    double total_propellant;
    double total_dry_mass;
    double total_reliability;
    double total_burn_time;
    double liftoff_twr;
    double min_twr;
    double dv_budget;
    double input_losses;
    double model_losses;
    double total_losses;
    double cda_equiv;
    double gravity_loss_model;
    double drag_loss_model;
    double max_q;
    double alt_at_max_q;
    double vel_at_max_q;
    double burnout_altitude[MAX_STAGES_ARR];
    double burnout_velocity[MAX_STAGES_ARR];
    double dv_stage[MAX_STAGES_ARR];
    double dry_mass_stage[MAX_STAGES_ARR];
    double initial_mass_stage[MAX_STAGES_ARR];
    double burnout_mass_stage[MAX_STAGES_ARR];
    double propellant_stage[MAX_STAGES_ARR];
    double burn_stage[MAX_STAGES_ARR];
    double twr_ignition_stage[MAX_STAGES_ARR];
    int valid;
} Result;

typedef struct {
    int n_stages;
    double min_mass;
    Result best;
} SearchOptimization;
;

void print_separator_line(void) {
    printf("------------------------------------------------\n");
}
// forward declarations
static void simulate_trajectory_2d(const Result *res, double cda_equiv, double step_time, double pitch_start_alt, double pitch_duration, double target_pitch_deg, double *grav_losses, double *drag_losses, double *max_q, double *alt_max_q, double *vel_max_q);

static int string_empty(const char *text) {
    while (*text) {
        if (*text != ' ' && *text != '\t' && *text != '\r' && *text != '\n') {
            return 0;
        }
        text++;
    }
    return 1;
}

static int read_line(const char *prompt, char *buffer, size_t size) {
    if (prompt != NULL) {
        printf("%s", prompt);
    }

    if (fgets(buffer, (int)size, stdin) == NULL) {
        return 0;
    }

    size_t len = strlen(buffer);
    if (len > 0 && buffer[len - 1] != '\n') {
        int c;
        while ((c = getchar()) != '\n' && c != EOF) {
        }
    }

    return 1;
}

static int parse_double(const char *testo, double *valore) {
    char *fine = NULL;
    double parsed = strtod(testo, &fine);

    if (fine == testo) {
        return 0;
    }

    while (*fine == ' ' || *fine == '\t' || *fine == '\r' || *fine == '\n') {
        fine++;
    }

    if (*fine != '\0') {
        return 0;
    }

    *valore = parsed;
    return 1;
}

static int parse_int(const char *testo, int *valore) {
    char *fine = NULL;
    long parsed = strtol(testo, &fine, 10);

    if (fine == testo) {
        return 0;
    }

    while (*fine == ' ' || *fine == '\t' || *fine == '\r' || *fine == '\n') {
        fine++;
    }

    if (*fine != '\0') {
        return 0;
    }

    *valore = (int)parsed;
    return 1;
}

static int chiedi_double(const char *prompt, double default_value, int usa_default, double minimo, double massimo, double *valore) {
    char buffer[INPUT_BUFFER_SIZE];

    for (;;) {
        if (!read_line(prompt, buffer, sizeof(buffer))) {
            return 0;
        }

        if (string_empty(buffer)) {
            if (usa_default) {
                *valore = default_value;
                return 1;
            }
            printf("Value required.\n");
            continue;
        }

        if (parse_double(buffer, valore) && *valore >= minimo && *valore <= massimo) {
            return 1;
        }

        printf("Invalid value. Enter a number between %.3f and %.3f.\n", minimo, massimo);
    }
}

static int chiedi_int(const char *prompt, int minimo, int massimo, int *valore) {
    char buffer[INPUT_BUFFER_SIZE];

    for (;;) {
        if (!read_line(prompt, buffer, sizeof(buffer))) {
            return 0;
        }

        if (parse_int(buffer, valore) && *valore >= minimo && *valore <= massimo) {
            return 1;
        }

        printf("Invalid value. Enter an integer between %d and %d.\n", minimo, massimo);
    }
}

static double estimate_model_losses(const Result *res) {
    double losses = 0.0;

    for (int i = 0; i < res->stages; i++) {
        double twr = res->twr_ignition_stage[i];
        double twr_factor = 1.0 / fmax(1.15, fmin(6.0, twr));
        double grav_loss = res->burn_stage[i] * G0 * (0.55 + 0.35 * twr_factor);
        double drag_loss = res->burn_stage[i] * (6.0 + 1.5 * res->stages) * twr_factor;
        losses += grav_loss + drag_loss;
    }

    return losses;
}

/* removed unused simula_ascesa(); replaced by simula_traiettoria_2d() */

static Result evaluate_configuration(int n_stages, Engine stages[], double payload, double dv_budget, const double dv_stages[], int verbose, int allow_low_twr) {
    double m_total = payload;
    double total_cost = 0;
    double total_propellant = 0;
    double total_dry = 0;
    double total_reliab = 1.0;
    double total_burn_time = 0.0;
    double min_twr = 1e9;
    double liftoff_twr = 0.0;
    Result result = {0};
    result.stages = n_stages;
    result.dv_budget = dv_budget;
    
    for (int i = n_stages - 1; i >= 0; i--) {
        double exp_val = exp(dv_stages[i] / (stages[i].isp * G0));

        /* Correct rocket equation: m0 = m_after * exp(dv/(Isp*g0)).
           Then stage_total = m0 - m_after; dry = epsilon * stage_total; prop = stage_total - dry. */
        double m0 = m_total * exp_val;
        double stage_total_mass = m0 - m_total;
        if (stage_total_mass < 0.0) {
            if (verbose) fprintf(stderr, "ERROR: negative stage mass in stage %d. Check parameters.\n", i+1);
            return result;
        }

        double dry_mass = stage_total_mass * stages[i].epsilon;
        // Apply small structural margin to dry mass to account for tanks/structure
        dry_mass *= STRUCTURAL_MASS_MARGIN;
        double prop = stage_total_mass - dry_mass;
        double mass_flow = stages[i].thrust / (stages[i].isp * G0);
        double burn_time = prop / mass_flow;
        double twr_ignition = stages[i].thrust / (m0 * G0);
        double twr_end_burn = stages[i].thrust / (m_total * G0);
        
        /* Require only non-negative thrust for upper stages; full T/W>=1 is only required
           for the first (booster) stage. Upper stages often ignite with T/W < 1. */
        if (twr_ignition <= 0.0) {
            if (verbose) printf("ERROR: stage %d has non-positive T/W (%.3f).\n", i + 1, twr_ignition);
            if (verbose) fprintf(stderr, "ERROR: ignition T/W stage %d = %.3f <= 0.0\n", i+1, twr_ignition);
            return result;
        }

        if (i == 0) {
            liftoff_twr = twr_ignition;
            if (liftoff_twr < 1.0) {
                if (verbose) printf("ERROR: T/W at liftoff insufficient to lift the vehicle (%.2f < 1.0).\n", liftoff_twr);
                    if (verbose) fprintf(stderr, "ERROR: liftoff T/W = %.2f < 1.0\n", liftoff_twr);
                return result;
            }
                if (liftoff_twr < MIN_TWR_DECOLLO) {
                    if (!allow_low_twr) {
                        if (verbose) printf("WARNING: low liftoff T/W (%.2f) but >1.0; recommended at least %.2f.\n", liftoff_twr, MIN_TWR_DECOLLO);
                        if (verbose) fprintf(stderr, "WARNING: liftoff T/W = %.2f < %.2f\n", liftoff_twr, MIN_TWR_DECOLLO);
                        // do not reject; just warn
                    } else {
                        if (verbose) printf("WARNING: low liftoff T/W (%.2f). Continuing on request.\n", liftoff_twr);
                    }
            }
        }

        if(twr_end_burn > MAX_G) {
            if(verbose) printf("WARNING: stage %d exceeds %.1fg limit at end of burn (%.2f g).\n", i + 1, MAX_G, twr_end_burn);
        }

        total_cost += (prop * COST_PER_KG_PROP) + (dry_mass * COST_PER_KG_DRY) + COST_PER_ENGINE + COST_STAGE_INTEGRATION;
        total_propellant += prop;
        total_dry += dry_mass;
        total_reliab *= stages[i].reliability;
        total_burn_time += burn_time;
        if (twr_ignition < min_twr) min_twr = twr_ignition;
        m_total = m0;

        result.dry_mass_stage[i] = dry_mass;
        result.propellant_stage[i] = prop;
        result.burn_stage[i] = burn_time;
        result.twr_ignition_stage[i] = twr_ignition;
            result.initial_mass_stage[i] = m0;
            result.burnout_mass_stage[i] = m_total;
    }
    
    result.launch_mass = m_total;
    result.total_cost = total_cost;
    result.total_propellant = total_propellant;
    result.total_dry_mass = total_dry;
    result.total_reliability = total_reliab;
    result.total_burn_time = total_burn_time;
    result.liftoff_twr = liftoff_twr;
    result.min_twr = min_twr;
    for (int i = 0; i < n_stages; i++) {
        result.dv_stage[i] = dv_stages[i];
    }
    result.valid = 1;

    if(verbose) {
        printf("Stages: %d | Launch mass: %.0f kg | Propellant: %.0f kg | Dry mass: %.0f kg | Cost: %.0f EUR | Burn time: %.1f s | Liftoff T/W: %.2f | Reliability: %.2f%%\n",
               n_stages, m_total, total_propellant, total_dry, total_cost, total_burn_time, liftoff_twr, total_reliab * 100.0);
    }

    return result;
}

static void search_dv_partition(int index, double dv_remaining, int n_stages, Engine stages[], double payload, double dv_current[], SearchOptimization *state, int allow_low_twr) {
    if (index == n_stages - 1) {
        dv_current[index] = dv_remaining;
        Result candidate = evaluate_configuration(n_stages, stages, payload, state->best.dv_budget, dv_current, 0, allow_low_twr);
        if (!candidate.valid) return;

        if (!state->best.valid || candidate.launch_mass < state->best.launch_mass) {
            state->best = candidate;
            state->min_mass = candidate.launch_mass;
        }
        return;
    }

    double min_needed = PASSO_DV;
    for (int i = index + 1; i < n_stages; i++) {
        min_needed += PASSO_DV;
    }

    for (double dv = PASSO_DV; dv <= dv_remaining - min_needed + 1e-9; dv += PASSO_DV) {
        dv_current[index] = dv;
        search_dv_partition(index + 1, dv_remaining - dv, n_stages, stages, payload, dv_current, state, allow_low_twr);
    }
}

static Result calculate_mission(int n_stages, Engine stages[], double payload, double dv_tot, double losses, int verbose, int allow_low_twr) {
    double dv_stages_current[MAX_STAGES_ARR] = {0.0};
    SearchOptimization state = { n_stages, 0.0, {0} };
    double total_losses = losses;
    Result last_valid = (Result){0};

    for (int iter = 0; iter < MAX_LOSSES_ITER; iter++) {
        double dv_tot_real = dv_tot * DELTA_V_MARGIN + total_losses;
        state.best = (Result){0};
        state.best.dv_budget = dv_tot_real;

        if (dv_tot_real < n_stages * PASSO_DV) {
            if (verbose) {
                printf("ERROR: delta-V insufficient for a numerically stable split with %d stages.\n", n_stages);
            }
            return state.best;
        }

        // Try an equal-Δv split first (works well for many practical profiles)
        double dv_tot_real_eq = dv_tot_real;
        double dv_eq = dv_tot_real_eq / n_stages;
        double dv_try[MAX_STAGES_ARR];
        for (int k = 0; k < n_stages; k++) dv_try[k] = dv_eq;
        Result cand_eq = evaluate_configuration(n_stages, stages, payload, dv_tot_real, dv_try, 0, allow_low_twr);
        if (cand_eq.valid) {
            state.best = cand_eq;
            state.min_mass = cand_eq.launch_mass;
        } else {

            search_dv_partition(0, dv_tot_real, n_stages, stages, payload, dv_stages_current, &state, allow_low_twr);

            if (!state.best.valid) return state.best;
        }

        last_valid = state.best;
        // Use the analytical model for losses here to avoid overly-conservative 2D sim
        double model_losses = estimate_model_losses(&last_valid);
        last_valid.max_q = 0.0;
        last_valid.alt_at_max_q = 0.0;
        last_valid.vel_at_max_q = 0.0;
        double new_total_losses = losses + model_losses;

        last_valid.input_losses = losses;
        last_valid.model_losses = model_losses;
        last_valid.total_losses = new_total_losses;
        last_valid.dv_budget = dv_tot * DELTA_V_MARGIN + new_total_losses;
        state.best = last_valid;

        if (fabs(new_total_losses - total_losses) < LOSSES_CONVERGENCE) {
            break;
        }

        total_losses = new_total_losses;
    }

        if (verbose) {
        printf("Optimized delta-V split with step %.0f m/s:\n", PASSO_DV);
        for (int i = 0; i < n_stages; i++) {
            printf("  Stage %d: %.0f m/s\n", i + 1, state.best.dv_stage[i]);
        }
            printf("Minimum mass found: %.0f kg | Cost: %.0f EUR\n", state.best.launch_mass, state.best.total_cost);
            printf("Estimated model losses: %.0f m/s | Total losses used: %.0f m/s\n", state.best.model_losses, state.best.total_losses);
    }
    
        return state.best;
}

static void write_report(const char *filename, const Engine stages[], const Result *res, double payload, double dv_tot, double losses) {
    FILE *f = fopen(filename, "w");
    if (!f) return;

    fprintf(f, "ROCKET ENGINEER ADVANCED - PRELIMINARY REPORT\n");
    fprintf(f, "Payload (kg): %.2f\n", payload);
    fprintf(f, "Requested Delta-V (m/s): %.2f\n", dv_tot);
    fprintf(f, "Estimated losses (m/s): %.2f\n", losses);
    fprintf(f, "Model losses (m/s): %.2f\n", res->model_losses);
    fprintf(f, "Total losses used (m/s): %.2f\n", res->total_losses);
    fprintf(f, "Delta-V with margin (m/s): %.2f\n", res->dv_budget);
    fprintf(f, "Stages: %d\n", res->stages);
    fprintf(f, "Launch mass (kg): %.2f\n", res->launch_mass);
    fprintf(f, "Total propellant (kg): %.2f\n", res->total_propellant);
    fprintf(f, "Total dry mass (kg): %.2f\n", res->total_dry_mass);
    fprintf(f, "Total cost (EUR): %.2f\n", res->total_cost);
    fprintf(f, "Total burn time (s): %.2f\n", res->total_burn_time);
    fprintf(f, "Liftoff T/W: %.2f\n", res->liftoff_twr);
    fprintf(f, "Combined reliability: %.4f\n", res->total_reliability);
    fprintf(f, "\nStage,DV_m_s,Isp_s,Epsilon,Thrust_N,Propellant_kg,DryMass_kg,Burn_s,TWR_ignition\n");
    for (int i = 0; i < res->stages; i++) {
        fprintf(f, "%d,%.2f,%.2f,%.4f,%.2f,%.2f,%.2f,%.2f,%.4f\n",
                i + 1,
                res->dv_stage[i],
                stages[i].isp,
                stages[i].epsilon,
                stages[i].thrust,
                res->propellant_stage[i],
                res->dry_mass_stage[i],
                res->burn_stage[i],
                res->twr_ignition_stage[i]);
    }

    fclose(f);
}

static int run_self_test(void) {
    Engine stage_ok[1] = {{300.0, 0.10, 15000.0, 0.99}};
    Engine stage_fail[1] = {{300.0, 0.10, 5000.0, 0.99}};
    double dv_zero[1] = {0.0};

    Result result_ok = evaluate_configuration(1, stage_ok, 1000.0, 0.0, dv_zero, 1, 0);
    double expected_twr = stage_ok[0].thrust / (1000.0 * G0);

    if (!result_ok.valid) {
        printf("SELF-TEST FAILED: nominal configuration rejected.\n");
        return 1;
    }

    if (fabs(result_ok.launch_mass - 1000.0) > 1e-6 ||
        fabs(result_ok.total_propellant) > 1e-6 ||
        fabs(result_ok.total_dry_mass) > 1e-6 ||
        fabs(result_ok.total_burn_time) > 1e-6 ||
        fabs(result_ok.liftoff_twr - expected_twr) > 1e-6) {
        printf("SELF-TEST FAILED: nominal values inconsistent.\n");
        return 1;
    }

    Result result_fail = evaluate_configuration(1, stage_fail, 1000.0, 0.0, dv_zero, 1, 0);
    if (result_fail.valid) {
        printf("SELF-TEST FAILED: invalid configuration accepted.\n");
        return 1;
    }

    printf("SELF-TEST OK\n");
    return 0;
}

int main(int argc, char **argv) {
    // If launched without arguments, try to start the Tkinter GUI (gui.py) first.
    if (argc == 1) {
        const char *prog = argv[0];
        char exe_dir[1024] = {0};
        const char *sep = strrchr(prog, '/');
        if (!sep) sep = strrchr(prog, '\\');
        if (sep) {
            size_t len = (size_t)(sep - prog);
            if (len >= sizeof(exe_dir)) len = sizeof(exe_dir) - 1;
            strncpy(exe_dir, prog, len);
            exe_dir[len] = '\0';
        } else {
            strcpy(exe_dir, ".");
        }

        char script_path[2048];
        const char *python_cmds[] = { "pyw", "pythonw", "python" };
        const char *candidates[4];
        char candidate0[2048];
        char candidate1[2048];
        char candidate2[2048];
        char candidate3[2048];

        snprintf(candidate0, sizeof(candidate0), "%s/gui.py", exe_dir);
        snprintf(candidate1, sizeof(candidate1), "%s/../gui.py", exe_dir);
        snprintf(candidate2, sizeof(candidate2), "./gui.py");
        snprintf(candidate3, sizeof(candidate3), "%s/../Rocket_Optimization_System/gui.py", exe_dir);

        candidates[0] = candidate0;
        candidates[1] = candidate1;
        candidates[2] = candidate2;
        candidates[3] = candidate3;

        int found = 0;
        for (size_t c = 0; c < sizeof(candidates)/sizeof(candidates[0]); ++c) {
            FILE *f = fopen(candidates[c], "r");
            if (f) { fclose(f); strncpy(script_path, candidates[c], sizeof(script_path)-1); script_path[sizeof(script_path)-1] = '\0'; found = 1; break; }
        }

        if (!found) {
            printf("[INFO] gui.py non trovato nei percorsi previsti; proseguo in modalita' CLI.\n");
        } else {
            int launched = 0;
            for (size_t i = 0; i < sizeof(python_cmds)/sizeof(python_cmds[0]); ++i) {
                char cmd[4096];
                if (strcmp(python_cmds[i], "python") == 0) {
                    snprintf(cmd, sizeof(cmd), "start \"\" python \"%s\"", script_path);
                } else {
                    snprintf(cmd, sizeof(cmd), "%s \"%s\"", python_cmds[i], script_path);
                }
                int rc = system(cmd);
                if (rc == 0) { launched = 1; break; }
            }
            if (launched) return 0;
            printf("[INFO] Failed to launch GUI; continuing in CLI mode.\n");
        }
    }
    double payload, dv_tot, losses;
    int n_selected;
    int allow_low_twr = 0;
    int montecarlo_iters = 0;
    int debug_eq = 0;

    if (argc > 1 && strcmp(argv[1], "--self-test") == 0) {
        return run_self_test();
    }

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--allow-low-twr") == 0) allow_low_twr = 1;
        if (strcmp(argv[i], "--montecarlo") == 0 && i + 1 < argc) {
            montecarlo_iters = atoi(argv[i+1]);
            i++;
        }
        if (strcmp(argv[i], "--debug-eq") == 0) {
            debug_eq = 1;
        }
    }

    setvbuf(stdout, NULL, _IONBF, 0);

    printf("==============================================\n");
    printf("   ROCKET ENGINEER ADVANCED - ATMOSPHERIC MODEL\n");
    printf("==============================================\n");
    if (!chiedi_double("Payload (kg): ", 0.0, 0, 0.0, 1e12, &payload)) return 1;
    if (!chiedi_double("Required orbital Delta-V (m/s): ", 0.0, 0, 0.0, 1e6, &dv_tot)) return 1;
    if (!chiedi_double("Estimated gravity/atmospheric losses (m/s) [2000]: ", DEFAULT_LOSSES, 1, 0.0, 1e6, &losses)) return 1;
    if (!chiedi_int("Number of rocket stages [1-5]: ", 1, MAX_STAGES, &n_selected)) return 1;

    if (losses == 0.0) {
        losses = DEFAULT_LOSSES;
    }

    if (payload < 0.0 || dv_tot < 0.0 || n_selected < 1 || n_selected > MAX_STAGES) {
        printf("[!] ERROR: payload and delta-V must be non-negative and number of stages must be between 1 and %d.\n", MAX_STAGES);
        return 1;
    }

    Engine stages[MAX_STAGES];
    for(int i = 0; i < n_selected; i++) {
        printf("\nStage configuration %d:\n", i+1);
        if (!chiedi_double("Isp (s): ", 0.0, 0, 1.0, 1e5, &stages[i].isp)) return 1;
        if (!chiedi_double("Epsilon: ", 0.0, 0, 0.0001, 0.9999, &stages[i].epsilon)) return 1;
        if (!chiedi_double("Thrust (N): ", 0.0, 0, 1.0, 1e12, &stages[i].thrust)) return 1;
        if (!chiedi_double("Reliability (0-1): ", 0.0, 0, 0.0, 1.0, &stages[i].reliability)) return 1;

        if (stages[i].isp <= 0.0 || stages[i].epsilon <= 0.0 || stages[i].epsilon >= 1.0 ||
            stages[i].thrust <= 0.0 || stages[i].reliability < 0.0 || stages[i].reliability > 1.0) {
            printf("[!] ERROR: invalid parameters for stage %d.\n", i+1);
            return 1;
        }
    }

    printf("\n================ CHOSEN CONFIGURATION =============\n");
    printf("User-chosen number of stages: %d\n", n_selected);
    print_separator_line();

        if (debug_eq) {
            double dv_each = (dv_tot * DELTA_V_MARGIN + losses) / n_selected;
                double dv_arr[MAX_STAGES_ARR];
                for (int k = 0; k < n_selected; k++) dv_arr[k] = dv_each;
                printf("[DEBUG] Running evaluation with equal split dv_each=%.2f m/s (verbose)\n", dv_each);
                Result debugres = evaluate_configuration(n_selected, stages, payload, dv_tot, dv_arr, 1, allow_low_twr);
                if (!debugres.valid) printf("[DEBUG] equal evaluation: NOT valid\n"); else printf("[DEBUG] equal evaluation: valid. Launch mass=%.0f kg\n", debugres.launch_mass);
        }

    Result final_result = calculate_mission(n_selected, stages, payload, dv_tot, losses, 1, allow_low_twr);
        if (!final_result.valid) {
        printf("[!] The chosen configuration is not physically feasible.\n");
        if (!allow_low_twr) {
            Result twr_diagnosis = calculate_mission(n_selected, stages, payload, dv_tot, losses, 0, 1);
            if (twr_diagnosis.valid) {
                double min_thrust = twr_diagnosis.launch_mass * G0 * MIN_TWR_DECOLLO;
                printf("[i] Profile becomes feasible if low T/W is allowed, but liftoff is too weak.\n");
                printf("[i] Estimated launch mass: %.0f kg | Recommended minimum liftoff thrust: %.0f N\n",
                       twr_diagnosis.launch_mass, min_thrust);
                  printf("[i] Current first stage thrust: %.0f N | Current T/W: %.2f\n",
                      stages[0].thrust, stages[0].thrust / (twr_diagnosis.launch_mass * G0));
            } else {
                printf("[i] No delta-V split satisfies Isp, epsilon, losses and mass constraints together.\n");
                printf("[i] Try reducing payload or delta-V, increasing Isp, reducing epsilon or increasing first stage thrust.\n");
                // Per ogni stadio, tentiamo di trovare moltiplicatori di spinta minimi che rendano la configurazione fattibile
                    // Quick global scaling test: try scaling all thrusts uniformly to find a feasible multiplier
                    {
                        Engine saved_all[MAX_STAGES];
                        for (int k = 0; k < n_selected; k++) saved_all[k] = stages[k];
                        double lowf = 1.0, highf = 1.0;
                        int found_any = 0;
                        for (int exp = 0; exp < 20; exp++) {
                            double factor = pow(2.0, exp);
                            for (int k = 0; k < n_selected; k++) saved_all[k].thrust = stages[k].thrust * factor;
                            Result r = calculate_mission(n_selected, saved_all, payload, dv_tot, losses, 0, allow_low_twr);
                            if (r.valid) { highf = factor; lowf = factor / 2.0; found_any = 1; break; }
                        }
                        if (found_any) {
                            // binary refine
                            for (int it = 0; it < 30; it++) {
                                double mid = (lowf + highf) / 2.0;
                                for (int k = 0; k < n_selected; k++) saved_all[k].thrust = stages[k].thrust * mid;
                                Result r = calculate_mission(n_selected, saved_all, payload, dv_tot, losses, 0, allow_low_twr);
                                if (r.valid) highf = mid; else lowf = mid;
                            }
                            printf("[i] Global suggestion: thrust multiplier ~ %.2f -> new first stage thrust ~ %.0f N\n",
                                highf, stages[0].thrust * highf);
                        }
                    }

                for (int sidx = 0; sidx < n_selected; sidx++) {
                    Engine saved[MAX_STAGES];
                    for (int k = 0; k < n_selected; k++) saved[k] = stages[k];
                    double low = 1.0, high = 1.0;
                    int found_thr = 0;
                    // exponential search to find an upper bound
                        for (int exp = 0; exp < 20; exp++) {
                        double factor = pow(2.0, exp);
                        for (int k = 0; k < n_selected; k++) saved[k] = stages[k];
                        saved[sidx].thrust = stages[sidx].thrust * factor;
                        Result r = calculate_mission(n_selected, saved, payload, dv_tot, losses, 0, allow_low_twr);
                        if (r.valid) { high = factor; low = factor / 2.0; found_thr = 1; break; }
                    }
                    if (!found_thr) {
                        printf("[i] Stage %d: no thrust within the tested limit (<= 2^20x).\n", sidx+1);
                        continue;
                    }
                    // binary refine between low and high
                    for (int it = 0; it < 30; it++) {
                        double mid = (low + high) / 2.0;
                        for (int k = 0; k < n_selected; k++) saved[k] = stages[k];
                        saved[sidx].thrust = stages[sidx].thrust * mid;
                        Result r = calculate_mission(n_selected, saved, payload, dv_tot, losses, 0, allow_low_twr);
                        if (r.valid) high = mid; else low = mid;
                    }
                    double required = stages[sidx].thrust * high;
                    printf("[i] Suggestion: Stage %d - estimated minimum thrust = %.0f N (factor ~ %.2f)\n", sidx+1, required, high);
                }
            }
        } else {
            printf("[i] Check requested delta-V, losses, epsilon and mass/payload.\n");
        }
        return 1;
    }

    printf("\n================ PRELIMINARY ASSESSMENT =============\n");
    printf("Note: model is preliminary; applies minimal launch constraints and reports indicators useful for preliminary sizing.\n");
    printf("Delta-V with margin and losses : %.2f m/s\n", final_result.dv_budget);
    printf("Input losses          : %.2f m/s\n", final_result.input_losses);
    printf("Model losses          : %.2f m/s\n", final_result.model_losses);
    printf("Total losses used     : %.2f m/s\n", final_result.total_losses);
    printf("Liftoff T/W           : %.2f\n", final_result.liftoff_twr);
    printf("Minimum stage T/W     : %.2f\n", final_result.min_twr);
    printf("Total burn time       : %.1f s\n", final_result.total_burn_time);
    printf("Combined reliability  : %.2f%%\n", final_result.total_reliability * 100.0);
    printf("Total propellant      : %.2f kg\n", final_result.total_propellant);
    printf("Total dry mass        : %.2f kg\n", final_result.total_dry_mass);
    printf("Mass/payload ratio    : %.2f\n", final_result.launch_mass / payload);
    printf("\n%-7s %-12s %-12s %-12s %-12s %-12s\n", "Stage", "DV(m/s)", "Prop(kg)", "Dry(kg)", "Burn(s)", "TWR init");
    print_separator_line();
    for (int i = 0; i < n_selected; i++) {
        printf("%-7d %-12.0f %-12.0f %-12.0f %-12.1f %-12.2f\n",
               i + 1,
               final_result.dv_stage[i],
               final_result.propellant_stage[i],
               final_result.dry_mass_stage[i],
               final_result.burn_stage[i],
               final_result.twr_ignition_stage[i]);
    }
    printf("======================================================\n");

    write_report("preliminary_report.txt", stages, &final_result, payload, dv_tot, losses);

    if (montecarlo_iters > 0) {
        // perform Monte-Carlo sampling
        printf("Running Monte Carlo with %d samples...\n", montecarlo_iters);
        srand((unsigned)time(NULL));
        double sum_mass = 0.0, sum_cost = 0.0, sum_prop = 0.0;
        double min_mass = 1e300, max_mass = 0.0;
        int valid_samples = 0;
        for (int it = 0; it < montecarlo_iters; it++) {
            Engine stages_mc[MAX_STAGES];
            for (int i = 0; i < n_selected; i++) {
                double rnd = 0.95 + ((double)rand() / RAND_MAX) * 0.10; // ±5%
                stages_mc[i].isp = stages[i].isp * rnd;
                stages_mc[i].epsilon = stages[i].epsilon * rnd;
                stages_mc[i].thrust = stages[i].thrust * rnd;
                stages_mc[i].reliability = fmax(0.0, fmin(1.0, stages[i].reliability * rnd));
            }
            Result r = calculate_mission(n_selected, stages_mc, payload, dv_tot, losses, 0, allow_low_twr);
            if (!r.valid) continue;
            valid_samples++;
            sum_mass += r.launch_mass; sum_cost += r.total_cost; sum_prop += r.total_propellant;
            if (r.launch_mass < min_mass) min_mass = r.launch_mass;
            if (r.launch_mass > max_mass) max_mass = r.launch_mass;
        }
        if (valid_samples > 0) {
            double mean_mass = sum_mass / valid_samples;
            printf("Monte Carlo: valid samples=%d | mean mass=%.0f kg | min=%.0f | max=%.0f\n", valid_samples, mean_mass, min_mass, max_mass);
        } else {
            printf("Monte Carlo: no valid samples found (check parameters).\n");
        }
    }

    return 0;
}

static void simulate_trajectory_2d(const Result *res, double cda_equiv, double step_time, double pitch_start_alt, double pitch_duration, double target_pitch_deg, double *grav_losses, double *drag_losses, double *max_q, double *alt_max_q, double *vel_max_q) {
    double t = 0.0;
    double alt = 0.0;
    double x = 0.0;
    double vx = 0.0, vz = 0.0; // horizontal, vertical
    double mass = res->launch_mass;
    double qmax = 0.0;
    double alt_at_qmax = 0.0, vel_at_qmax = 0.0;
    double grav_loss = 0.0, drag_loss = 0.0;

    int stage = 0;
    double rho = RHO_SEA_LEVEL;

    while (stage < res->stages) {
        double burn = res->burn_stage[stage];
        if (burn <= 0.0) { stage++; continue; }

        double thrust = res->twr_ignition_stage[stage] * (res->initial_mass_stage[stage]) * G0;
        double mdot = res->propellant_stage[stage] / burn;

        for (double seg = 0.0; seg < burn; seg += step_time) {
            rho = RHO_SEA_LEVEL * exp(-alt / ATM_SCALE_HEIGHT);

            double pitch_rad = M_PI_2; // start vertical
            if (alt >= pitch_start_alt) {
                double frac = fmin(1.0, (alt - pitch_start_alt) / fmax(1e-3, pitch_duration));
                double target_rad = target_pitch_deg * M_PI / 180.0;
                pitch_rad = M_PI_2 + (target_rad - M_PI_2) * frac;
            }

            double thrust_x = thrust * cos(pitch_rad);
            double thrust_z = thrust * sin(pitch_rad);

            double v = sqrt(vx*vx + vz*vz);
            double drag = 0.5 * rho * v * v * cda_equiv;

            double drag_x = (v > 1e-6) ? drag * (vx / v) : 0.0;
            double drag_z = (v > 1e-6) ? drag * (vz / v) : drag;

            double g_local = G0 * (EARTH_RADIUS * EARTH_RADIUS) / ((EARTH_RADIUS + alt) * (EARTH_RADIUS + alt));

            double ax = (thrust_x - drag_x) / mass;
            double az = (thrust_z - drag_z) / mass - g_local;

            vx += ax * step_time;
            vz += az * step_time;
            x += vx * step_time;
            alt += vz * step_time;
            if (alt < 0) alt = 0;

            grav_loss += g_local * step_time;
            drag_loss += (drag / mass) * step_time;

            double q = 0.5 * rho * v * v;
            if (q > qmax) { qmax = q; alt_at_qmax = alt; vel_at_qmax = v; }

            mass -= mdot * step_time;
            t += step_time;
        }

        stage++;
    }

    if (grav_losses) *grav_losses = grav_loss;
    if (drag_losses) *drag_losses = drag_loss;
    if (max_q) *max_q = qmax;
    if (alt_max_q) *alt_max_q = alt_at_qmax;
    if (vel_max_q) *vel_max_q = vel_at_qmax;
}

// forward declaration
// forward declaration is above; using simulate_trajectory_2d implementation