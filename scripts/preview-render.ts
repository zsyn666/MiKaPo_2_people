// Manual preview renderer: loads a bundled PMX with reze-engine and draws it
// onto a full-page canvas. Open /preview/<i> in a real browser, the model
// renders and stays; screenshot the page into public/models/_previews.
//
// Camera/model params mirror src/components/main-scene.tsx exactly — the same
// follow cam, the same default engine camera config — so the preview matches
// what the app shows.
import { Engine, Model, Vec3 } from "reze-engine"

const injected = (window as unknown as { __MODEL_PATH__?: string }).__MODEL_PATH__
const params = new URLSearchParams(location.search)
const modelPath =
  injected ??
  params.get("model") ??
  (location.hash.length > 1 ? location.hash.slice(1) : "")

const W = 512
const H = 640
const canvas = document.createElement("canvas")
canvas.width = W
canvas.height = H
canvas.style.cssText = `position:fixed;inset:0;margin:auto;width:${W}px;height:${H}px;background:#1a1a22;`
document.body.style.cssText = "margin:0;background:#0f0f13;"
document.body.appendChild(canvas)

const status = document.createElement("div")
status.style.cssText =
  "position:fixed;bottom:10px;left:0;right:0;text-align:center;color:#888;font:12px monospace;"
document.body.appendChild(status)

async function main() {
  if (!modelPath) {
    status.textContent = `modelPath empty. URL: ${location.href}`
    return
  }
  try {
    // Same engine config as MainScene single mode: default follow cam config.
    const engine = new Engine(canvas, {
      bloom: { color: new Vec3(0.5, 0.1, 0.9), intensity: 0.03 },
      camera: { distance: 30 },
    })
    await engine.init()
    engine.setIKEnabled(false)

    const model: Model = await engine.loadModel("preview", modelPath)
    await engine.autoStyleGroups("preview")

    // Identical to main-scene's followModels("single"):
    //   setCameraFollow(model, "センター", new Vec3(0, 3, 0), 0.15)
    // The engine keeps its default beta (Math.PI / 2.5) and alpha — the app's
    // exact framing.
    engine.setCameraFollow(model, "センター", new Vec3(0, 3, 0), 0.15)

    // Render indefinitely — the user screenshots whenever the model is framed.
    engine.runRenderLoop(() => {
      status.textContent = modelPath
    })
  } catch (err) {
    status.textContent = `ERR ${err instanceof Error ? err.message : String(err)}`
    console.error(err)
  }
}

main()
