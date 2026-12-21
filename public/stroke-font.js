/**
 * Font vettoriale a tratto singolo (single-stroke) per plotter 2 DOF + Penna
 * Ogni carattere è definito su griglia normalizzata x ∈ [0, 1], y ∈ [0, 1] (y=0 in basso, y=1 in alto)
 * come array di tratti (strokes); ogni tratto è un array di [x, y].
 */
(function (global) {
  const GLYPHS = {
    A: [[[0, 0], [0.5, 1], [1, 0]], [[0.2, 0.35], [0.8, 0.35]]],
    B: [[[0, 0], [0, 1], [0.65, 1], [0.85, 0.85], [0.85, 0.65], [0.65, 0.5], [0, 0.5]], [[0.65, 0.5], [0.9, 0.35], [0.9, 0.15], [0.65, 0], [0, 0]]],
    C: [[[0.9, 0.82], [0.65, 1], [0.25, 1], [0, 0.75], [0, 0.25], [0.25, 0], [0.65, 0], [0.9, 0.18]]],
    D: [[[0, 0], [0, 1], [0.55, 1], [0.9, 0.75], [0.9, 0.25], [0.55, 0], [0, 0]]],
    E: [[[0.85, 1], [0, 1], [0, 0], [0.85, 0]], [[0, 0.52], [0.68, 0.52]]],
    F: [[[0.85, 1], [0, 1], [0, 0]], [[0, 0.52], [0.68, 0.52]]],
    G: [[[0.9, 0.82], [0.65, 1], [0.25, 1], [0, 0.75], [0, 0.25], [0.25, 0], [0.75, 0], [0.9, 0.2], [0.9, 0.45], [0.5, 0.45]]],
    H: [[[0, 0], [0, 1]], [[0.9, 0], [0.9, 1]], [[0, 0.5], [0.9, 0.5]]],
    I: [[[0.15, 1], [0.75, 1]], [[0.45, 1], [0.45, 0]], [[0.15, 0], [0.75, 0]]],
    J: [[[0.2, 1], [0.85, 1]], [[0.65, 1], [0.65, 0.2], [0.45, 0], [0.15, 0], [0, 0.2]]],
    K: [[[0, 0], [0, 1]], [[0.85, 1], [0, 0.45], [0.9, 0]]],
    L: [[[0, 1], [0, 0], [0.85, 0]]],
    M: [[[0, 0], [0, 1], [0.5, 0.35], [1, 1], [1, 0]]],
    N: [[[0, 0], [0, 1], [0.88, 0], [0.88, 1]]],
    O: [[[0.25, 0], [0.7, 0], [0.95, 0.25], [0.95, 0.75], [0.7, 1], [0.25, 1], [0, 0.75], [0, 0.25], [0.25, 0]]],
    P: [[[0, 0], [0, 1], [0.65, 1], [0.9, 0.82], [0.9, 0.62], [0.65, 0.45], [0, 0.45]]],
    Q: [[[0.25, 0], [0.7, 0], [0.95, 0.25], [0.95, 0.75], [0.7, 1], [0.25, 1], [0, 0.75], [0, 0.25], [0.25, 0]], [[0.58, 0.28], [0.98, -0.05]]],
    R: [[[0, 0], [0, 1], [0.65, 1], [0.88, 0.82], [0.88, 0.62], [0.65, 0.48], [0, 0.48]], [[0.45, 0.48], [0.9, 0]]],
    S: [[[0.88, 0.84], [0.65, 1], [0.25, 1], [0.05, 0.82], [0.05, 0.62], [0.85, 0.38], [0.85, 0.16], [0.62, 0], [0.22, 0], [0, 0.18]]],
    T: [[[0, 1], [0.9, 1]], [[0.45, 1], [0.45, 0]]],
    U: [[[0, 1], [0, 0.25], [0.22, 0], [0.68, 0], [0.9, 0.25], [0.9, 1]]],
    V: [[[0, 1], [0.45, 0], [0.9, 1]]],
    W: [[[0, 1], [0.22, 0], [0.5, 0.6], [0.78, 0], [1, 1]]],
    X: [[[0, 1], [0.9, 0]], [[0.9, 1], [0, 0]]],
    Y: [[[0, 1], [0.45, 0.48], [0.9, 1]], [[0.45, 0.48], [0.45, 0]]],
    Z: [[[0, 1], [0.9, 1], [0, 0], [0.9, 0]]],
    '0': [[[0.2, 0], [0.65, 0], [0.85, 0.22], [0.85, 0.78], [0.65, 1], [0.2, 1], [0, 0.78], [0, 0.22], [0.2, 0]], [[0.15, 0.18], [0.7, 0.82]]],
    '1': [[[0.2, 0.78], [0.5, 1], [0.5, 0]], [[0.2, 0], [0.8, 0]]],
    '2': [[[0.05, 0.78], [0.25, 1], [0.65, 1], [0.85, 0.8], [0.85, 0.6], [0, 0], [0.88, 0]]],
    '3': [[[0.05, 0.85], [0.28, 1], [0.68, 1], [0.85, 0.82], [0.85, 0.65], [0.55, 0.52], [0.35, 0.52]], [[0.55, 0.52], [0.88, 0.36], [0.88, 0.18], [0.68, 0], [0.25, 0], [0.05, 0.15]]],
    '4': [[[0.68, 0], [0.68, 1], [0, 0.32], [0.9, 0.32]]],
    '5': [[[0.82, 1], [0.08, 1], [0.05, 0.55], [0.62, 0.55], [0.85, 0.38], [0.85, 0.16], [0.62, 0], [0.2, 0], [0.02, 0.15]]],
    '6': [[[0.8, 0.86], [0.58, 1], [0.22, 1], [0, 0.75], [0, 0.2], [0.22, 0], [0.65, 0], [0.85, 0.2], [0.85, 0.42], [0.62, 0.55], [0, 0.55]]],
    '7': [[[0, 1], [0.88, 1], [0.32, 0]]],
    '8': [[[0.22, 0.52], [0.05, 0.68], [0.05, 0.85], [0.25, 1], [0.65, 1], [0.82, 0.85], [0.82, 0.68], [0.65, 0.52], [0.22, 0.52], [0, 0.35], [0, 0.16], [0.22, 0], [0.65, 0], [0.88, 0.16], [0.88, 0.35], [0.65, 0.52]]],
    '9': [[[0.85, 0.52], [0.22, 0.52], [0.02, 0.68], [0.02, 0.85], [0.24, 1], [0.65, 1], [0.85, 0.8], [0.85, 0.22], [0.62, 0], [0.22, 0], [0.08, 0.12]]],
    '-': [[[0.15, 0.5], [0.75, 0.5]]],
    '!': [[[0.45, 1], [0.45, 0.28]], [[0.45, 0.08], [0.45, 0]]],
    '.': [[[0.42, 0.06], [0.48, 0.06], [0.48, 0], [0.42, 0], [0.42, 0.06]]],
    '+': [[[0.45, 0.2], [0.45, 0.8]], [[0.15, 0.5], [0.75, 0.5]]]
  };

  /**
   * Converte una stringa in lista di punti [x, y, pen] centrati su (centerX, centerY)
   * dentro un rettangolo di larghezza maxWidth e altezza charHeight.
   */
  function textToPoints(rawText, centerX, centerY, maxWidth, charHeight) {
    const text = String(rawText || '').trim().toUpperCase().slice(0, 12);
    if (!text) return [];

    const spacing = 0.32;
    const totalUnits = text.length + Math.max(0, text.length - 1) * spacing;
    const h = Math.min(charHeight, maxWidth / Math.max(totalUnits * 0.72, 1));
    const charW = h * 0.72;
    const gap = charW * spacing;
    const fullW = text.length * charW + Math.max(0, text.length - 1) * gap;

    const startX = centerX - fullW / 2;
    const baseY = centerY - h / 2;
    const out = [];

    for (let i = 0; i < text.length; i++) {
      const ch = text[i];
      const strokes = GLYPHS[ch];
      if (!strokes) continue; // spazio o carattere non gestito
      const ox = startX + i * (charW + gap);
      for (const stroke of strokes) {
        for (let j = 0; j < stroke.length; j++) {
          const [gx, gy] = stroke[j];
          const x = ox + gx * charW;
          const y = baseY + gy * h;
          out.push([x, y, j === 0 ? 0 : 1]);
        }
      }
    }
    return out;
  }

  /**
   * Converte una stringa in lista di punti [x, y, pen] partendo esattamente da (startX, startY)
   * come angolo in basso a sinistra della prima lettera, con altezza charHeight (cm).
   */
  function textToPointsFromStart(rawText, startX, startY, charHeight) {
    const text = String(rawText || '').trim().toUpperCase().slice(0, 14);
    if (!text) return [];

    const h = Math.max(1.0, Number(charHeight) || 4.5);
    const charW = h * 0.72;
    const gap = charW * 0.32;
    const out = [];

    for (let i = 0; i < text.length; i++) {
      const ch = text[i];
      const strokes = GLYPHS[ch];
      if (!strokes) continue;
      const ox = startX + i * (charW + gap);
      for (const stroke of strokes) {
        for (let j = 0; j < stroke.length; j++) {
          const [gx, gy] = stroke[j];
          out.push([ox + gx * charW, startY + gy * h, j === 0 ? 0 : 1]);
        }
      }
    }
    return out;
  }

  global.StrokeFont = { textToPoints, textToPointsFromStart };
})(window);
