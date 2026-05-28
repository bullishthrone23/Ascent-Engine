import math

G0 = 9.80665
PASSO_DV = 250.0
DELTA_V_MARGIN = 1.05
DEFAULT_LOSSES = 2000.0
STRUCTURAL_MASS_MARGIN = 1.15
MAX_STADI = 5

# profile from GUI
payload = 20000.0
dv_tot = 9400.0
losses = 2000.0
n_stadi = 3
stadi = [
    {'isp':285.0, 'epsilon':0.08, 'thrust':7600000.0},
    {'isp':310.0, 'epsilon':0.10, 'thrust':950000.0},
    {'isp':445.0, 'epsilon':0.12, 'thrust':120000.0},
]

def valuta_configurazione(n_stadi, stadi, payload, dv_budget, dv_stadi, allow_low_twr=False, verbose=False):
    m_totale = payload
    risultato = {'valido':False}
    for i in range(n_stadi-1, -1, -1):
        s = stadi[i]
        dv = dv_stadi[i]
        exp_val = math.exp(dv / (s['isp'] * G0))
        denom = 1.0 - s['epsilon'] * (exp_val - 1.0)
        if denom <= 0.0:
            if verbose:
                print(f"denom<=0 at stage {i+1}, exp_val={exp_val:.3e}, epsilon={s['epsilon']}")
            return risultato
        m0 = (m_totale * exp_val) / denom
        massa_stage_totale = m0 - m_totale
        massa_secca = massa_stage_totale * s['epsilon']
        massa_secca *= STRUCTURAL_MASS_MARGIN
        prop = massa_stage_totale - massa_secca
        massa_flusso = s['thrust'] / (s['isp'] * G0)
        if massa_flusso<=0:
            if verbose: print('invalid mass flow')
            return risultato
        tempo_burn = prop / massa_flusso
        twr_ignizione = s['thrust'] / (m0 * G0)
        if twr_ignizione < 1.0:
            if verbose: print(f"twr_ignizione <1 at stage{i+1}: twr={twr_ignizione:.3f}")
            return risultato
        if i==0:
            twr_decollo = twr_ignizione
            if twr_decollo < 1.20 and not allow_low_twr:
                if verbose: print(f"twr_decollo too low: {twr_decollo:.3f}")
                return risultato
        # update
        m_totale = m0
    risultato['valido']=True
    risultato['massa_decollo']=m_totale
    return risultato

# brute force search for dv partition
losses_total = losses
found = False
best = None
# iterate like C: initial dv_tot_reale = dv_tot*DELTA_V_MARGIN + perdite_totali
# we will try limited depth search

def search(n_stadi, dv_total_real, stadi, payload, allow_low_twr=False):
    dv_corr = [0.0]*n_stadi
    results = []
    def rec(idx, dv_rem):
        if idx==n_stadi-1:
            dv_corr[idx]=dv_rem
            r = valuta_configurazione(n_stadi, stadi, payload, dv_total_real, dv_corr, allow_low_twr, verbose=False)
            if r['valido']:
                results.append((list(dv_corr), r))
            return
        # ensure remaining can be at least PASSO_DV*(remaining stages)
        min_needed = PASSO_DV*(n_stadi - idx)
        start = PASSO_DV
        while start <= dv_rem - PASSO_DV*(n_stadi - idx -1) + 1e-9:
            dv_corr[idx]=start
            rec(idx+1, dv_rem - start)
            start += PASSO_DV
    rec(0, dv_total_real)
    return results

for allow in [False, True]:
    losses_total = losses
    dv_tot_reale = dv_tot*DELTA_V_MARGIN + losses_total
    print(f"Trying allow_low_twr={allow}, initial dv_budget={dv_tot_reale}")
    res = search(n_stadi, dv_tot_reale, stadi, payload, allow_low_twr=allow)
    print(f"Found {len(res)} valid partitions")
    if len(res)>0:
        found=True
        best = res[0]
        break

if not found:
    print("No valid partition found with given profile. Trying to diagnose reasons...")
    # Try scanning per-stage dv to find denom or twr failures
    dv_test = [250, 500, 1000, 2000, 3000, 4000]
    for i in range(n_stadi):
        for dv in dv_test:
            dv_st = [250]*(n_stadi)
            dv_st[i]=dv
            r = valuta_configurazione(n_stadi, stadi, payload, 0, dv_st, allow_low_twr=True, verbose=False)
            if not r['valido']:
                # check detailed verbose
                print(f"Stage {i+1} dv={dv} -> invalid; detailed:")
                valuta_configurazione(n_stadi, stadi, payload, 0, dv_st, allow_low_twr=True, verbose=True)

print('done')
