/// <reference lib="webworker" />
// MediaPipe holistic detection worker. Detection takes ~20-30ms per frame; on
// the main thread that blocked the WebGPU render loop and capped the app at
// ~20 FPS. Here it shares nothing with rendering — frames arrive as transferred
// ImageBitmaps, results go back as plain landmark arrays.
//
// Two modes:
//  - single: one HolisticLandmarker over the full frame (the original behaviour).
//  - dual:   the frame is split left/right and each half feeds its own
//            HolisticLandmarker, so two people in one camera stream drive two
//            skeletons. The two results are emitted in one message: index 0 =
//            left half, index 1 = right half.
import { FilesetResolver, HolisticLandmarker, HolisticLandmarkerResult, ImageSource } from "@mediapipe/tasks-vision"

export type PoseWorkerRequest =
  | { type: "init"; dual?: boolean }
  | { type: "mode"; running: "VIDEO" | "IMAGE"; dual?: boolean }
  | { type: "video"; bitmap: ImageBitmap; ts: number; mediaTs: number; dual?: boolean }
  | { type: "image"; bitmap: ImageBitmap; mediaTs: number }
  | { type: "reset" }

/** Subset of HolisticLandmarkerResult the app consumes (structured-clone friendly).
 * Face ships as mesh landmarks: the blendshape subgraph doesn't run on the
 * holistic GPU delegate ("No support of const"), so the face solver measures
 * geometry on the mesh instead. */
export interface PoseWorkerResult {
  poseWorldLandmarks: HolisticLandmarkerResult["poseWorldLandmarks"]
  leftHandWorldLandmarks: HolisticLandmarkerResult["leftHandWorldLandmarks"]
  rightHandWorldLandmarks: HolisticLandmarkerResult["rightHandWorldLandmarks"]
  faceLandmarks: HolisticLandmarkerResult["faceLandmarks"]
}

export type PoseWorkerResponse =
  | { type: "ready" }
  | { type: "result"; result: PoseWorkerResult; mediaTs: number }
  | { type: "error"; message: string }

let landmarkerA: HolisticLandmarker | null = null
let landmarkerB: HolisticLandmarker | null = null
let runningMode: "VIDEO" | "IMAGE" = "VIDEO"
let dual = false

let vision: Awaited<ReturnType<typeof FilesetResolver.forVisionTasks>> | null = null

const post = (msg: PoseWorkerResponse) => (self as unknown as Worker).postMessage(msg)

const makeLandmarker = async (): Promise<HolisticLandmarker> => {
  const createOptions = {
    baseOptions: {
      modelAssetPath:
        "https://storage.googleapis.com/mediapipe-models/holistic_landmarker/holistic_landmarker/float16/latest/holistic_landmarker.task",
      delegate: "GPU" as const,
    },
    minPosePresenceConfidence: 0.7,
    minPoseDetectionConfidence: 0.7,
    minFaceDetectionConfidence: 0.4,
    minHandLandmarksConfidence: 0.95,
    runningMode: "VIDEO" as const,
  }
  try {
    return await HolisticLandmarker.createFromOptions(vision!, createOptions)
  } catch (gpuError) {
    console.warn("GPU delegate failed in worker, falling back to CPU:", gpuError)
    return HolisticLandmarker.createFromOptions(vision!, {
      ...createOptions,
      baseOptions: { ...createOptions.baseOptions, delegate: "CPU" },
    })
  }
}

/** Keep the second instance in sync with the requested mode. Creating/closing
 *  it reallocates WASM memory, so it is only created when dual is on. */
const applyDual = async () => {
  if (dual && !landmarkerB) landmarkerB = await makeLandmarker()
  if (!dual && landmarkerB) {
    landmarkerB.close()
    landmarkerB = null
  }
}

const resultOf = (result: HolisticLandmarkerResult): PoseWorkerResult => ({
  poseWorldLandmarks: result.poseWorldLandmarks,
  leftHandWorldLandmarks: result.leftHandWorldLandmarks,
  rightHandWorldLandmarks: result.rightHandWorldLandmarks,
  faceLandmarks: result.faceLandmarks,
})

const emit = (result: PoseWorkerResult, mediaTs: number) => {
  post({ type: "result", mediaTs, result })
}

/** Serialize one full-frame or half-frame detect, resolving with the trimmed
 *  result — the two dual landmarkers never race each other inside the shared
 *  WASM graph. */
const detectSerial = (landmarker: HolisticLandmarker, bitmap: ImageSource, ts: number) =>
  new Promise<PoseWorkerResult>((resolve, reject) => {
    const done = (result: HolisticLandmarkerResult) => resolve(resultOf(result))
    try {
      if (runningMode === "VIDEO") landmarker.detectForVideo(bitmap, ts, done)
      else landmarker.detect(bitmap, done)
    } catch (err) {
      reject(err)
    }
  })

/** Two reused half-frame canvases — one per side. Allocated lazily at first dual frame. */
let leftCanvas: OffscreenCanvas | null = null
let rightCanvas: OffscreenCanvas | null = null
let leftCtx: OffscreenCanvasRenderingContext2D | null = null
let rightCtx: OffscreenCanvasRenderingContext2D | null = null

const ensureDualCanvases = (w: number, h: number) => {
  if (leftCanvas?.width === w && leftCanvas?.height === h) return
  leftCanvas = new OffscreenCanvas(w, h)
  rightCanvas = new OffscreenCanvas(w, h)
  leftCtx = leftCanvas.getContext("2d")
  rightCtx = rightCanvas.getContext("2d")
}

/** Physically crop the frame into its left and right halves. `src` is the full
 *  ImageBitmap; each half is drawn scaled to the SAME pixel size as the source
 *  half (image coords stay uniform for Holistic). */
const splitForDual = (src: ImageBitmap) => {
  const halfW = Math.max(1, Math.floor(src.width / 2))
  ensureDualCanvases(halfW, src.height)
  leftCtx?.drawImage(src, 0, 0, halfW, src.height, 0, 0, halfW, src.height)
  rightCtx?.drawImage(src, halfW, 0, src.width - halfW, src.height, 0, 0, halfW, src.height)
}

/** Merge two single-person results into one two-person result (index 0 = left,
 *  index 1 = right). Each side is normalized to at most one person, so the
 *  indices never shift when one side is empty. */
const concatResults = (a: PoseWorkerResult, b: PoseWorkerResult): PoseWorkerResult => ({
  poseWorldLandmarks: [a.poseWorldLandmarks[0], b.poseWorldLandmarks[0]],
  leftHandWorldLandmarks: [a.leftHandWorldLandmarks[0], b.leftHandWorldLandmarks[0]],
  rightHandWorldLandmarks: [a.rightHandWorldLandmarks[0], b.rightHandWorldLandmarks[0]],
  faceLandmarks: [a.faceLandmarks[0], b.faceLandmarks[0]],
})

/** Dual detection: left half first, then right half — serialized so the shared
 *  WASM graph never runs two detects concurrently. Both land in ONE message. */
const detectDual = async (src: ImageBitmap, ts: number, mediaTs: number) => {
  if (!landmarkerA || !landmarkerB) return
  splitForDual(src)
  if (!leftCanvas || !rightCanvas) return
  const left = await detectSerial(landmarkerA, leftCanvas, ts)
  const right = await detectSerial(landmarkerB, rightCanvas, ts)
  emit(concatResults(left, right), mediaTs)
}

async function init(): Promise<void> {
  vision = await FilesetResolver.forVisionTasks(
    "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.32/wasm",
  )

  landmarkerA = await makeLandmarker()
  // Second instance only created when dual mode is requested — creating it
  // eagerly would double the WASM memory/GPU footprint for single users.
  if (dual) landmarkerB = await makeLandmarker()

  // Warm up: force shader compilation / tensor allocation before the first real frame.
  try {
    const canvas = new OffscreenCanvas(256, 256)
    const ctx = canvas.getContext("2d")
    if (ctx) {
      ctx.fillStyle = "#808080"
      ctx.fillRect(0, 0, 256, 256)
    }
    await new Promise<void>((resolve) => {
      landmarkerA!.detectForVideo(canvas, performance.now(), () => resolve())
    })
    if (landmarkerB) {
      await new Promise<void>((resolve) => {
        landmarkerB!.detectForVideo(canvas, performance.now(), () => resolve())
      })
    }
  } catch (warmupError) {
    console.warn("MediaPipe warmup failed (non-fatal):", warmupError)
  }

  post({ type: "ready" })
}

self.onmessage = async (e: MessageEvent<PoseWorkerRequest>) => {
  const msg = e.data
  try {
    switch (msg.type) {
      case "init":
        if (msg.dual !== undefined) dual = msg.dual
        await init()
        break
      case "mode":
        if (msg.dual !== undefined) dual = msg.dual
        await applyDual()
        if (msg.running !== runningMode && landmarkerA) {
          await landmarkerA.setOptions({ runningMode: msg.running })
          if (landmarkerB) await landmarkerB.setOptions({ runningMode: msg.running })
          runningMode = msg.running
        }
        break
      case "reset":
        // Between stills, the landmarker must forget the previous one. Its
        // graph carries tracker state even in IMAGE mode, so two uploads in a
        // row show the second easing out of the first — visible in the raw
        // landmarks, before any solving. setOptions rebuilds the graph, which
        // is the documented way to clear it without rebuilding the model.
        if (landmarkerA) await landmarkerA.setOptions({ runningMode })
        if (landmarkerB) await landmarkerB.setOptions({ runningMode })
        break
      case "video":
        if (landmarkerA && runningMode === "VIDEO") {
          if (msg.dual) {
            await detectDual(msg.bitmap, msg.ts, msg.mediaTs)
          } else {
            landmarkerA.detectForVideo(msg.bitmap, msg.ts, (result) => emit(resultOf(result), msg.mediaTs))
          }
        }
        msg.bitmap.close()
        break
      case "image":
        if (landmarkerA && runningMode === "IMAGE") {
          landmarkerA.detect(msg.bitmap, (result) => emit(resultOf(result), msg.mediaTs))
        }
        msg.bitmap.close()
        break
    }
  } catch (err) {
    post({ type: "error", message: err instanceof Error ? err.message : String(err) })
  }
}
