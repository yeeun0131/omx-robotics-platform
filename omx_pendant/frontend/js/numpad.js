// Reusable Doosan-style On-Screen Numeric Keypad modal (tablet-friendly, zero OS keyboard needed)

export function createNumpad() {
  const modal = document.getElementById('numpadModal');
  const titleEl = document.getElementById('npTitle');
  const rangeEl = document.getElementById('npRange');
  const displayEl = document.getElementById('npDisplay');

  let cfg = { value: '0', min: -999, max: 999, decimals: 1, onApply: null };

  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  function updateDisplay() {
    displayEl.textContent = cfg.value || '0';
  }

  function close() {
    modal.classList.add('hidden');
  }

  function open({ title, value, min, max, unit = '', decimals = 1, onApply }) {
    cfg = {
      value: decimals > 0 ? Number(value).toFixed(decimals).replace(/\.00$/, '') : String(Math.round(Number(value))),
      min: Number(min),
      max: Number(max),
      decimals,
      onApply,
    };
    titleEl.textContent = title;
    rangeEl.textContent = `${min} ~ ${max} ${unit}`.trim();
    updateDisplay();
    modal.classList.remove('hidden');
  }

  modal.querySelectorAll('[data-npk]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const k = btn.dataset.npk;
      if (k === '±') {
        if (cfg.value.startsWith('-')) cfg.value = cfg.value.slice(1);
        else if (cfg.value !== '0' && cfg.value !== '') cfg.value = '-' + cfg.value;
      } else if (k === '.') {
        if (!cfg.value.includes('.')) cfg.value = (cfg.value || '0') + '.';
      } else {
        cfg.value = cfg.value === '0' ? k : (cfg.value === '-0' ? '-' + k : cfg.value + k);
      }
      updateDisplay();
    });
  });

  modal.querySelectorAll('[data-npadj]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const cur = parseFloat(cfg.value) || 0;
      const next = clamp(cur + Number(btn.dataset.npadj), cfg.min, cfg.max);
      cfg.value = cfg.decimals > 0 ? String(Number(next.toFixed(cfg.decimals))) : String(Math.round(next));
      updateDisplay();
    });
  });

  document.getElementById('npBsBtn').addEventListener('click', () => {
    cfg.value = cfg.value.length > 1 ? cfg.value.slice(0, -1) : '0';
    if (cfg.value === '-') cfg.value = '0';
    updateDisplay();
  });
  document.getElementById('npClearBtn').addEventListener('click', () => {
    cfg.value = '0';
    updateDisplay();
  });
  document.getElementById('npCancelBtn').addEventListener('click', close);
  document.getElementById('npOkBtn').addEventListener('click', () => {
    const raw = parseFloat(cfg.value);
    const num = Number.isFinite(raw) ? clamp(raw, cfg.min, cfg.max) : cfg.min;
    const cb = cfg.onApply;
    close();
    cb?.(num);
  });

  return { open, close };
}
