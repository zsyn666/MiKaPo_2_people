import { BUNDLED_MODELS } from "@/lib/models"

export const dynamic = "force-static"

/** Manual-preview entry: open /preview/0, /preview/1, ... in a real browser to
 *  see the bundled model rendered by reze-engine, then screenshot it into
 *  public/models/_previews/{label}.png yourself. Served as a plain HTML
 *  response (no Next streaming) so the injected model path is read reliably. */
export async function GET(_req: Request, { params }: { params: Promise<{ index: string }> }) {
  const { index } = await params
  const i = Number(index)
  const model = Number.isInteger(i) ? BUNDLED_MODELS[i] : undefined
  if (!model) return new Response("not found", { status: 404 })
  const html = `<!doctype html>
<html lang="zh">
<head><meta charset="utf-8"><title>Preview ${i}</title>
<style>html,body{margin:0;padding:0;background:#1a1a22}</style></head>
<body>
<script>window.__MODEL_PATH__ = ${JSON.stringify(model.pmxPath)};</script>
<script type="module" src="/preview-render.js?v=5"></script>
</body></html>`
  return new Response(html, {
    headers: { "content-type": "text/html; charset=utf-8" },
  })
}
