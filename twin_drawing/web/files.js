// ---- 파일 읽기: 단일 HTML 버전은 내장 데이터를, 서버 버전은 파일을 쓴다 ----
export async function fetchBuffer(path) {
  const packed = window.OMX_ASSETS?.[path];
  if (packed) {
    const bytes = Uint8Array.from(atob(packed), (c) => c.charCodeAt(0));
    return new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();
  }
  const r = await fetch(path);
  if (!r.ok) throw new Error(`${path} (${r.status})`);
  return r.arrayBuffer();
}
export const fetchText = async (p) => new TextDecoder().decode(await fetchBuffer(p));
