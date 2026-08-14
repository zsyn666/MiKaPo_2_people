"use client"

import { useRef, useEffect, useCallback, useState, type ChangeEvent, type InputHTMLAttributes } from "react"
import Link from "next/link"
import { FolderOpen, Github, RefreshCw, X } from "lucide-react"
import { Button } from "@/components/ui/button"

import {
  Engine,
  type AnimationClip,
  EngineStats,
  MaterialPresetMap,
  Model,
  Quat,
  Vec3,
  parsePmxFolderInput,
  pmxFileAtRelativePath,
} from "reze-engine"

import { MotionCapture } from "./motion-capture"
import Loading from "./loading"
import { ModeSelect, type CaptureMode, type ModeChoice } from "./mode-select"
import { DEFAULT_MODEL_SELECTION, type ModelSelection } from "@/lib/models"

/** The captured clip is registered under its own name and never played, so
 *  exporting cannot disturb the pose the user is driving live. */
const EXPORT_CLIP_NAME = "mikapo-capture"
import { BoneState, SOLVER_REST_BONES, type BodyCollider } from "@/lib/solver"
import { FaceSolverResult } from "@/lib/face-blendshape-solver"

/** Stable engine keys for the bundled default PMX — folder uploads swap via removeModel + new id. */
const DEFAULT_MODEL_KEY = "mikapo"
const DEFAULT_MODEL_KEY_B = "mikapo2"

/** Dual-mode side-by-side spacing on the x axis (model units). */
const DUAL_SPACING = 12

// Whether this build ships the demo model (absent = on). Set
// NEXT_PUBLIC_USE_DEFAULT_ASSETS=false to boot empty; parsed leniently, same
// convention as reze-design. Read at build time (NEXT_PUBLIC_ inlines it).
const NO = ["false", "0", "off", "no"]
const USE_DEFAULT_ASSETS = !NO.includes((process.env.NEXT_PUBLIC_USE_DEFAULT_ASSETS ?? "").trim().toLowerCase())

/** Style-group hints for the bundled 闪耀赛罗/塞尔凯特 PMX (exact material names). Fed to
 *  `engine.autoStyleGroups` as overrides: these win, then the engine's built-in
 *  JP/CN/EN name hints fill in anything else — so an arbitrary standard MMD
 *  upload still auto-styles even though we only enumerate the default model here. */
const DEFAULT_STYLE_OVERRIDES: MaterialPresetMap = {
  eye: ["眼睛", "眼白", "目白", "右瞳", "左瞳", "眉毛", "eyebrow", "eyelash"],
  face: ["脸", "face01"],
  body: ["皮肤", "skin"],
  hair: ["头发", "hair_f"],
  cloth_smooth: [
    "衣服",
    "裙子",
    "裙带",
    "裙布",
    "外套",
    "外套饰",
    "裤子",
    "裤子0",
    "腿环",
    "发饰",
    "鞋子",
    "鞋子饰",
    "shirt",
    "shoes",
    "shorts",
    "trigger",
    "dress",
    "hair_accessory",
    "cloth01_shoes",
  ],
  stockings: ["袜子", "stockings"],
  metal: ["metal01", "earring"],
}

function fileStem(filename: string) {
  const i = filename.lastIndexOf(".")
  return i >= 0 ? filename.slice(0, i) : filename
}

/** webkitdirectory attrs — cast kept outside JSX so `<` is not parsed as a tag */
const pmxFolderInputAttrs = {
  webkitdirectory: "",
  mozdirectory: "",
} as InputHTMLAttributes<HTMLInputElement>

export default function MainScene() {
  const canvasRef = useRef<HTMLCanvasElement>(null)
  const modelRefs = useRef<(Model | null)[]>([])
  const engineRef = useRef<Engine | null>(null)
  /** Engine registry names for removeModel when replacing avatars. */
  const loadedModelNamesRef = useRef<string[]>([])
  const pmxFolderInputRef = useRef<HTMLInputElement>(null)
  /** Bumped on folder upload so a still-in-flight default `loadModel` can discard its result. */
  const loadGenerationRef = useRef(0)
  const [mode, setMode] = useState<CaptureMode | null>(null)
  /** Models chosen in the picker; kept across mode switches. */
  const [modelSelection, setModelSelection] = useState<ModelSelection>(DEFAULT_MODEL_SELECTION)
  const [modelLoaded, setModelLoaded] = useState(false)
  const [restPose, setRestPose] = useState<(Record<string, Vec3> | null)[]>([null, null])
  const [colliders, setColliders] = useState<(BodyCollider[] | null)[]>([null, null])
  const [modelMorphs, setModelMorphs] = useState<(string[] | null)[]>([null, null])
  const [mediaPipeReady, setMediaPipeReady] = useState(false)
  /** After `engine.init()` — folder picker is safe (loadModel still async for default PMX). */
  const [engineInited, setEngineInited] = useState(false)
  const [engineError, setEngineError] = useState<string | null>(null)
  const [stats, setStats] = useState<EngineStats | null>(null)
  const [pmxPickFiles, setPmxPickFiles] = useState<File[] | null>(null)
  const [pmxPickPaths, setPmxPickPaths] = useState<string[]>([])
  const [pmxPickSelected, setPmxPickSelected] = useState("")
  /** Which avatar a folder upload replaces: 0 = left/main, 1 = right (dual only). */
  const [targetPlayer, setTargetPlayer] = useState(0)

  /** Frame the characters: single mode rides センター like reze-design; dual
   *  mode orbits the midpoint between the two models so both stay in shot. */
  const followModels = useCallback(
    (mode: CaptureMode) => {
      const engine = engineRef.current
      if (!engine) return
      if (mode === "single") {
        const model = modelRefs.current[0]
        if (model) engine.setCameraFollow(model, "センター", new Vec3(0, 3, 0), 0.15)
        return
      }
      const a = modelRefs.current[0]
      const b = modelRefs.current[1]
      if (a && b) {
        // Static midpoint — engine's orbit smoothing then rides it smoothly.
        engine.setCameraFollow(a, "センター", new Vec3(DUAL_SPACING, 3, 0), 0.15)
      } else if (a) {
        engine.setCameraFollow(a, "センター", new Vec3(0, 3, 0), 0.15)
      } else if (b) {
        engine.setCameraFollow(b, "センター", new Vec3(0, 3, 0), 0.15)
      }
    },
    [],
  )

  const buildRestPose = useCallback((player: number, model: Model) => {
    const dict: Record<string, Vec3> = {}
    for (const name of SOLVER_REST_BONES) {
      try {
        const p = model.getBoneWorldPosition(name)
        if (p) dict[name] = new Vec3(p.x, p.y, p.z)
      } catch {
        // bone missing — solver falls back to DEFAULT_REFS
      }
    }
    setRestPose((prev) => {
      const next = [...prev]
      next[player] = dict
      return next
    })

    // The model's own rigid bodies double as its body volume: the author already
    // shaped capsules to fit this character. The solver uses them to keep arms
    // out of the chest (MMD physics never tests these pairs — they are all
    // bone-following statics, so the broadphase drops them).
    const bones = model.getSkeleton().bones
    setColliders((prev) => {
      const next = [...prev]
      next[player] = model
        .getRigidbodies()
        .map((rb) => ({
          bone: bones[rb.boneIndex]?.name ?? "",
          shape: rb.shape as number,
          size: { x: rb.size.x, y: rb.size.y, z: rb.size.z },
          position: { x: rb.shapePosition.x, y: rb.shapePosition.y, z: rb.shapePosition.z },
        }))
      return next
    })

    // Morph list for blendshape mapping resolution. reze-engine keeps this
    // private today — worth upstreaming a public getMorphNames() (resetAllMorphs
    // already iterates the same data).
    try {
      const morphs = (model as unknown as { morphing?: { morphs?: { name: string }[] } }).morphing?.morphs
      setModelMorphs((prev) => {
        const next = [...prev]
        next[player] = morphs ? morphs.map((m) => m.name) : null
        return next
      })
    } catch {
      setModelMorphs((prev) => {
        const next = [...prev]
        next[player] = null
        return next
      })
    }
  }, [])

  const loadDefaultModel = useCallback(
    async (engine: Engine, player: number, path: string) => {
      const key = player === 0 ? DEFAULT_MODEL_KEY : DEFAULT_MODEL_KEY_B
      const genBefore = loadGenerationRef.current
      const model = await engine.loadModel(key, path)
      if (genBefore !== loadGenerationRef.current) {
        try {
          engine.removeModel(key)
        } catch {
          /* raced folder upload already replaced registry */
        }
        return null
      }
      modelRefs.current[player] = model
      loadedModelNamesRef.current[player] = key
      await engine.autoStyleGroups(key, DEFAULT_STYLE_OVERRIDES)
      if (mode === "dual") {
        engine.setModelTransform(key, {
          position: new Vec3(player === 0 ? -DUAL_SPACING : DUAL_SPACING, 0, 0),
          visible: true,
        })
      }
      buildRestPose(player, model)
      return model
    },
    [buildRestPose, mode],
  )

  const initEngine = useCallback(
    async (mode: CaptureMode) => {
      if (!canvasRef.current) return
      try {
        const engine = new Engine(canvasRef.current, {
          bloom: { color: new Vec3(0.5, 0.1, 0.9), intensity: 0.03 },
          // Further out than the engine default: a capture is watched whole —
          // raised arms and a deep crouch both have to stay in frame.
          camera: { distance: mode === "dual" ? 58 : 30 },
        })
        engineRef.current = engine
        // Reset per-mode model slots so a stale ref from a previous mode never leaks in.
        modelRefs.current = []
        loadedModelNamesRef.current = []
        await engine.init()
        setEngineInited(true)
        // MiKaPo poses the skeleton itself — FK rotations written every frame,
        // no clip playing — so the engine must not also run IK and fight them.
        // The exported motion still carries its own per-chain state for whoever
        // plays it back.
        engine.setIKEnabled(false)
        engine.runRenderLoop(() => {
          setStats(engine.getStats())
        })

        engine.addGround({ diffuseColor: new Vec3(0.9, 0.1, 0.9) })

        if (!USE_DEFAULT_ASSETS) {
          // No bundled model: the scene boots empty (ground only) and the user
          // brings their own PMX via the folder picker.
          setEngineError(null)
          return
        }

        const paths = mode === "single" ? [modelSelection.left.pmxPath] : [modelSelection.left.pmxPath, modelSelection.right.pmxPath]
        const results = await Promise.allSettled(paths.map((path, player) => loadDefaultModel(engine, player, path)))
        if (results.some((r) => r.status === "fulfilled")) {
          setModelLoaded(true)
          followModels(mode)
          setEngineError(null)
        }
        const rejected = results.filter((r): r is PromiseRejectedResult => r.status === "rejected")
        if (rejected.length > 0) {
          setEngineError(rejected[0].reason instanceof Error ? rejected[0].reason.message : "Model load failed")
        }
      } catch (error) {
        setEngineError(error instanceof Error ? error.message : "Unknown error")
      }
    },
    [followModels, loadDefaultModel, modelSelection],
  )

  useEffect(() => {
    if (!mode) return
    void initEngine(mode)
    return () => {
      if (engineRef.current) {
        engineRef.current.dispose()
        engineRef.current = null
      }
    }
  }, [mode, initEngine])

  const loadPmxFromFolder = useCallback(
    async (player: number, files: File[], pmxFile: File) => {
      const engine = engineRef.current
      if (!engine) {
        window.alert("Viewport is not ready yet. Wait for initialization, then try again.")
        return
      }
      loadGenerationRef.current += 1
      const stem = fileStem(pmxFile.name)
      const instanceKey = `u_${crypto.randomUUID().replace(/-/g, "").slice(0, 16)}`
      try {
        const oldKey = loadedModelNamesRef.current[player]
        try {
          if (oldKey) engine.removeModel(oldKey)
        } catch {
          /* removeModel no-op if name stale */
        }
        const model = await engine.loadModel(instanceKey, { files, pmxFile })
        await new Promise((resolve) => requestAnimationFrame(resolve))
        model.setName(stem)
        modelRefs.current[player] = model
        loadedModelNamesRef.current[player] = instanceKey
        await engine.autoStyleGroups(instanceKey, DEFAULT_STYLE_OVERRIDES)
        if (mode === "dual") {
          engine.setModelTransform(instanceKey, {
            position: new Vec3(player === 0 ? -DUAL_SPACING : DUAL_SPACING, 0, 0),
            visible: true,
          })
        }
        setModelLoaded(true)
        buildRestPose(player, model)
        if (mode) followModels(mode)
        setEngineError(null)
      } catch (e) {
        console.error("[pmx-upload] loadModel failed:", e)
        window.alert(e instanceof Error ? e.message : String(e))
      }
    },
    [buildRestPose, followModels, mode],
  )

  const onPickPmxFolder = useCallback(
    async (e: ChangeEvent<HTMLInputElement>) => {
      try {
        const picked = parsePmxFolderInput(e.target.files)
        e.target.value = ""

        if (picked.status === "empty") return
        if (picked.status === "not_directory") {
          window.alert("Please select a folder, not individual files.")
          return
        }
        if (picked.status === "no_pmx") {
          window.alert("No .pmx file in the selected folder.")
          return
        }

        setPmxPickFiles(null)
        setPmxPickPaths([])
        setPmxPickSelected("")

        if (picked.status === "single") {
          await loadPmxFromFolder(targetPlayer, picked.files, picked.pmxFile)
        } else {
          setPmxPickFiles(picked.files)
          setPmxPickPaths(picked.pmxRelativePaths)
          setPmxPickSelected(picked.pmxRelativePaths[0] ?? "")
        }
      } catch (err) {
        console.error("[pmx-folder]", err)
        window.alert(err instanceof Error ? err.message : String(err))
      }
    },
    [loadPmxFromFolder, targetPlayer],
  )

  const onConfirmPmxPick = useCallback(async () => {
    const files = pmxPickFiles
    const path = pmxPickSelected
    if (!files || !path) return
    const pmxFile = pmxFileAtRelativePath(files, path)
    if (!pmxFile) {
      window.alert("Could not find the selected PMX file.")
      return
    }
    await loadPmxFromFolder(targetPlayer, files, pmxFile)
    setPmxPickFiles(null)
    setPmxPickPaths([])
    setPmxPickSelected("")
  }, [loadPmxFromFolder, pmxPickFiles, pmxPickSelected, targetPlayer])

  const dismissPmxPickDialog = useCallback(() => {
    setPmxPickFiles(null)
    setPmxPickPaths([])
    setPmxPickSelected("")
  }, [])

  const pmxPickDialogOpen = Boolean(pmxPickFiles && pmxPickPaths.length > 1)

  useEffect(() => {
    if (!pmxPickDialogOpen) return
    const onKey = (ev: KeyboardEvent) => {
      if (ev.key === "Escape") dismissPmxPickDialog()
    }
    window.addEventListener("keydown", onKey)
    return () => window.removeEventListener("keydown", onKey)
  }, [dismissPmxPickDialog, pmxPickDialogOpen])

  const applyPose = useCallback(
    (player: number, boneStates: BoneState[], tweenMs: number = 30) => {
      if (!engineRef.current) return
      const model = modelRefs.current[player]
      if (!model) return
      const pose: Record<string, Quat> = {}
      const moves: Record<string, Vec3> = {}
      for (const bone of boneStates) {
        pose[bone.name] = new Quat(bone.rotation.x, bone.rotation.y, bone.rotation.z, bone.rotation.w)
        // センター and the leg IK bones carry translation — the body's height
        // over the ground and where each foot lands.
        if (bone.translation) {
          moves[bone.name] = new Vec3(bone.translation.x, bone.translation.y, bone.translation.z)
        }
      }
      if (Object.keys(pose).length > 0) {
        model.rotateBones(pose, tweenMs)
      }
      if (Object.keys(moves).length > 0) {
        model.moveBones(moves, tweenMs)
      }
    },
    [engineRef],
  )

  /**
   * Captured motion → a .vmd on disk.
   *
   * The clip goes through the model, so the ENGINE writes the file — the same
   * writer Reze Studio exports through. That is what makes a capture from here
   * open there, and in MMD, without a second VMD implementation to keep correct.
   * The clip is registered under its own name and never played, so the live pose
   * the user is still driving is untouched.
   */
  const exportVmd = useCallback((clip: AnimationClip) => {
    const model = modelRefs.current[0]
    if (!model || clip.frameCount === 0) return
    model.loadClip(EXPORT_CLIP_NAME, clip)
    const buffer = model.exportVmd(EXPORT_CLIP_NAME)
    const url = URL.createObjectURL(new Blob([buffer], { type: "application/octet-stream" }))
    const link = document.createElement("a")
    link.href = url
    link.download = `mikapo-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, "-")}.vmd`
    link.click()
    URL.revokeObjectURL(url)
  }, [])

  const resetModels = useCallback(() => {
    for (const model of modelRefs.current) {
      model?.resetAllBones()
      model?.resetAllMorphs()
    }
  }, [])

  const applyFace = useCallback(
    (player: number, faceResult: FaceSolverResult, tweenMs: number = 30) => {
      if (!engineRef.current) return
      const model = modelRefs.current[player]
      if (!model) return

      // Apply eye bone rotations (左目, 右目)
      if (faceResult.boneStates.length > 0) {
        const pose: Record<string, Quat> = {}
        for (const bone of faceResult.boneStates) {
          pose[bone.name] = new Quat(bone.rotation.x, bone.rotation.y, bone.rotation.z, bone.rotation.w)
        }
        model.rotateBones(pose, tweenMs)
      }

      // Morph weights are already resolved to this model's actual morph names
      // by FaceBlendshapeSolver.configure().
      for (const [name, weight] of Object.entries(faceResult.morphWeights)) {
        model.setMorphWeight(name, weight, tweenMs)
      }
    },
    [engineRef],
  )

  return (
    <div className="w-full h-full">
      <input
        ref={pmxFolderInputRef}
        type="file"
        className="fixed right-0 top-0 -z-10 h-px w-px opacity-0"
        multiple
        {...pmxFolderInputAttrs}
        onChange={onPickPmxFolder}
      />

      {!mode ? (
        <ModeSelect
          current={mode}
          defaultModels={modelSelection}
          onSelect={(choice: ModeChoice) => {
            setModelSelection(choice.models)
            setMode(choice.mode)
          }}
        />
      ) : null}

      <header className="absolute inset-x-0 top-0 z-20 flex h-12 items-center justify-between gap-3 px-4">
        {/* Left brand — desktop only. Hidden on mobile (takes no width via `hidden`),
            so `justify-between` snaps the right cluster to the corner. */}
        <div className="hidden items-baseline gap-2 md:flex">
          <span className="text-sm font-semibold tracking-tight text-white">MiKaPo</span>
          <span className="hidden text-xs text-white/50 lg:inline">Real-time MMD motion capture</span>
        </div>

        <div className="ml-auto flex items-center gap-1.5">
          {/* Desktop-only cluster */}
          <div className="hidden items-center gap-1.5 md:flex">
            {stats && (
              <span className="rounded-md border border-white/10 bg-white/5 px-2 py-1 font-mono text-[11px] tabular-nums text-white/70">
                {stats.fps} FPS
              </span>
            )}

            <div className="h-4 w-px bg-white/10" />

            <div className="flex items-center">
              <Button
                variant="ghost"
                size="sm"
                asChild
                className="h-8 px-2.5 text-xs font-normal text-white/70 hover:bg-white/10 hover:text-white"
              >
                <Link href="https://reze.one" target="_blank">
                  Engine
                </Link>
              </Button>
              <Button
                variant="ghost"
                size="sm"
                asChild
                className="h-8 px-2.5 text-xs font-normal text-white/70 hover:bg-white/10 hover:text-white"
              >
                <Link href="https://reze.studio" target="_blank">
                  Animation
                </Link>
              </Button>
              <Button
                variant="ghost"
                size="sm"
                asChild
                className="h-8 px-2.5 text-xs font-normal text-white/70 hover:bg-white/10 hover:text-white"
              >
                <Link href="https://reze.design" target="_blank">
                  Design
                </Link>
              </Button>
            </div>

            <div className="h-4 w-px bg-white/10" />

            {mode === "dual" && (
              <>
                <div className="flex items-center rounded-md border border-white/10 bg-white/5 p-0.5">
                  <button
                    type="button"
                    onClick={() => setTargetPlayer(0)}
                    className={`rounded px-2 py-1 text-[11px] transition-colors ${
                      targetPlayer === 0 ? "bg-white/15 text-white" : "text-white/50 hover:text-white"
                    }`}
                  >
                    左
                  </button>
                  <button
                    type="button"
                    onClick={() => setTargetPlayer(1)}
                    className={`rounded px-2 py-1 text-[11px] transition-colors ${
                      targetPlayer === 1 ? "bg-white/15 text-white" : "text-white/50 hover:text-white"
                    }`}
                  >
                    右
                  </button>
                </div>
                <div className="h-4 w-px bg-white/10" />
              </>
            )}

            <Button
              type="button"
              variant="secondary"
              size="sm"
              disabled={!engineInited}
              className="h-8 gap-1 border border-white/10 bg-white/10 px-2 text-xs font-normal text-white hover:bg-white/15 disabled:opacity-50 has-[>svg]:px-2"
              onClick={() => pmxFolderInputRef.current?.click()}
            >
              <FolderOpen className="size-3.5" />
              {mode === "dual" ? `替换${targetPlayer === 0 ? "左" : "右"}模型` : "Use Your Model"}
            </Button>
          </div>

          {/* Mobile-only brand — sits next to GitHub icon */}
          <span className="text-sm font-semibold tracking-tight text-white md:hidden">MiKaPo</span>

          {/* GitHub — always visible (mobile + desktop) */}
          <Button
            variant="ghost"
            size="icon"
            asChild
            className="size-8 text-white/70 hover:bg-white/10 hover:text-white"
          >
            <Link href="https://github.com/AmyangXYZ/MiKaPo" target="_blank" aria-label="GitHub">
              <Github className="size-4" />
            </Link>
          </Button>

          {/* Mode switch — always visible */}
          <Button
            variant="ghost"
            size="icon"
            className="size-8 text-white/70 hover:bg-white/10 hover:text-white"
            aria-label="切换模式"
            title="切换模式 / 更换模型"
            onClick={() => setMode(null)}
          >
            <RefreshCw className="size-4" />
          </Button>
        </div>
      </header>

      {pmxPickDialogOpen ? (
        <div className="fixed inset-0 z-50 flex items-center justify-center p-4">
          <button
            type="button"
            aria-label="Dismiss"
            className="absolute inset-0 bg-black/60 backdrop-blur-sm"
            onClick={dismissPmxPickDialog}
          />
          <div
            role="dialog"
            aria-modal="true"
            aria-labelledby="pmx-picker-title"
            className="relative z-[1] w-full max-w-md rounded-xl border border-white/10 bg-zinc-950/85 p-5 text-white shadow-2xl shadow-black/50 backdrop-blur-xl"
          >
            <div className="mb-1 flex items-start justify-between gap-3">
              <h2 id="pmx-picker-title" className="text-sm font-semibold tracking-tight">
                Multiple .pmx files in folder
              </h2>
              <Button
                type="button"
                variant="ghost"
                size="icon"
                className="-mr-1 -mt-1 size-7 shrink-0 text-white/70 hover:bg-white/10 hover:text-white"
                aria-label="Close"
                onClick={dismissPmxPickDialog}
              >
                <X className="size-4" />
              </Button>
            </div>
            <p className="mb-4 text-xs text-white/60">Pick which model to load.</p>
            <select
              className="mb-5 w-full rounded-md border border-white/10 bg-white/5 px-2.5 py-2 text-sm text-white outline-none focus-visible:border-white/30 focus-visible:ring-2 focus-visible:ring-white/20"
              value={pmxPickSelected}
              onChange={(ev) => setPmxPickSelected(ev.target.value)}
            >
              {pmxPickPaths.map((p) => (
                <option key={p} value={p} className="bg-zinc-900 text-white">
                  {p}
                </option>
              ))}
            </select>
            <div className="flex flex-row justify-end gap-2">
              <Button
                type="button"
                variant="ghost"
                size="sm"
                className="h-8 text-xs text-white/70 hover:bg-white/10 hover:text-white"
                onClick={dismissPmxPickDialog}
              >
                Cancel
              </Button>
              <Button
                type="button"
                size="sm"
                className="h-8 bg-white text-xs text-black hover:bg-white/90"
                onClick={() => void onConfirmPmxPick()}
              >
                Load selected
              </Button>
            </div>
          </div>
        </div>
      ) : null}

      <MotionCapture
        applyPose={applyPose}
        applyFace={applyFace}
        mode={mode}
        modelLoaded={modelLoaded}
        onMediaPipeReadyChange={setMediaPipeReady}
        resetModel={resetModels}
        restPose={restPose}
        colliders={colliders}
        modelMorphs={modelMorphs}
        exportVmd={exportVmd}
      />

      {/* One message at a time. A failed boot leaves `modelLoaded` false, so the
          loader kept counting dots underneath the error that explained why it
          never would finish — two centred overlays, both unreadable. */}
      {engineError ? (
        <div className="fixed inset-0 z-50 flex items-center justify-center p-6">
          <div className="max-w-md rounded-xl border border-red-400/20 bg-zinc-950/90 px-5 py-4 text-center text-sm leading-relaxed text-red-300 shadow-2xl shadow-black/40 backdrop-blur-md">
            {engineError}
          </div>
        </div>
      ) : (
        <Loading modelLoaded={modelLoaded} mediaPipeReady={mediaPipeReady} />
      )}
      <canvas ref={canvasRef} className="absolute top-0 left-0 w-full h-full z-1 outline-none" />
    </div>
  )
}
