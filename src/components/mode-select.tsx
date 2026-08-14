import { useEffect, useRef, useState } from "react"
import { ChevronDown, ChevronLeft, User, Users } from "lucide-react"
import { Button } from "@/components/ui/button"
import { BUNDLED_MODELS, DEFAULT_MODEL_SELECTION, type BundledModel, type ModelSelection } from "@/lib/models"

export type CaptureMode = "single" | "dual"

/** What the picker returns: the mode plus which bundled models to load. */
export interface ModeChoice {
  mode: CaptureMode
  models: ModelSelection
}

const MODES: {
  mode: CaptureMode
  title: string
  description: string
  icon: typeof User
}[] = [
  {
    mode: "single",
    title: "单人模式",
    description: "一个摄像头捕捉一个人，驱动一个模型。完整支持手指、手腕扭转与面部表情。",
    icon: User,
  },
  {
    mode: "dual",
    title: "双人模式",
    description: "两个人各站在画面左右半边，各驱动一个模型。可为左右选择不同的默认模型。",
    icon: Users,
  },
]

/** A model dropdown with a hover preview. `side` is which slot it edits. */
function ModelPicker({
  value,
  onPick,
  preview,
}: {
  value: BundledModel
  onPick: (pmxPath: string) => void
  preview?: string | null
}) {
  const [open, setOpen] = useState(false)
  const [hover, setHover] = useState<BundledModel>(value)
  const [imgFailed, setImgFailed] = useState(false)
  /** Show the preview only while the pointer is over this picker. */
  const [shown, setShown] = useState(false)
  const ref = useRef<HTMLDivElement>(null)

  useEffect(() => {
    if (!open) return
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") setOpen(false)
    }
    const onDoc = (e: MouseEvent) => {
      if (ref.current && !ref.current.contains(e.target as Node)) setOpen(false)
    }
    window.addEventListener("keydown", onKey)
    document.addEventListener("mousedown", onDoc)
    return () => {
      window.removeEventListener("keydown", onKey)
      document.removeEventListener("mousedown", onDoc)
    }
  }, [open])

  const img = (m: BundledModel) =>
    m.preview && preview !== null ? (
      // eslint-disable-next-line @next/next/no-img-element
      <img
        src={m.preview}
        alt=""
        onError={() => setImgFailed(true)}
        onLoad={() => setImgFailed(false)}
        className="max-h-full max-w-full rounded-md object-contain"
      />
    ) : null

  return (
    <div
      ref={ref}
      className="relative"
      onMouseEnter={() => setShown(true)}
      onMouseLeave={() => setShown(false)}
    >
      <button
        type="button"
        onClick={() => setOpen((o) => !o)}
        className="flex w-full items-center justify-between gap-2 rounded-md border border-white/10 bg-white/5 px-2.5 py-2 text-sm text-white outline-none focus-visible:border-white/30 focus-visible:ring-2 focus-visible:ring-white/20"
      >
        <span className="truncate">{value.label}</span>
        <ChevronDown className="size-3.5 shrink-0 text-white/40" />
      </button>
      {open && (
        <div className="absolute left-0 right-0 top-full z-10 mt-1 max-h-60 overflow-y-auto rounded-md border border-white/10 bg-zinc-900/95 py-1 shadow-xl shadow-black/50 backdrop-blur-xl">
          {BUNDLED_MODELS.map((m) => (
            <button
              key={m.pmxPath}
              type="button"
              onMouseEnter={() => {
                setHover(m)
                setImgFailed(false)
              }}
              onClick={() => {
                onPick(m.pmxPath)
                setOpen(false)
              }}
              className={`block w-full truncate px-3 py-1.5 text-left text-sm transition-colors ${
                m.pmxPath === value.pmxPath ? "bg-white/10 text-white" : "text-white/70 hover:bg-white/5 hover:text-white"
              }`}
            >
              {m.label}
            </button>
          ))}
        </div>
      )}
      {preview !== null && shown && (
        <div className="pointer-events-none absolute right-full top-0 z-20 mr-3 hidden h-56 w-40 items-center justify-center rounded-lg border border-white/10 bg-zinc-900/95 p-2 shadow-xl shadow-black/50 md:flex">
          {img(hover)}
          {(!hover.preview || imgFailed) && <span className="text-xs text-white/40">暂无预览</span>}
        </div>
      )}
    </div>
  )
}

export function ModeSelect({
  onSelect,
  current,
  defaultModels,
}: {
  onSelect: (choice: ModeChoice) => void
  /** Currently active mode, when re-opening the picker mid-session. */
  current: CaptureMode | null
  /** Last chosen models, so switching modes keeps the user's picks. */
  defaultModels?: ModelSelection | null
}) {
  const [step, setStep] = useState<CaptureMode | null>(current)
  const [models, setModels] = useState<ModelSelection>(defaultModels ?? DEFAULT_MODEL_SELECTION)

  // Mode card clicked → move to model pick step.
  const pickMode = (mode: CaptureMode) => {
    setStep(mode)
  }

  // Confirm → hand mode + chosen models back to the scene.
  const confirm = () => {
    onSelect({ mode: step!, models })
  }

  const setSide = (side: "left" | "right", pmxPath: string) => {
    const model = BUNDLED_MODELS.find((m) => m.pmxPath === pmxPath)
    if (!model) return
    setModels((prev) => ({ ...prev, [side]: model }))
  }

  return (
    <div className="fixed inset-0 z-[60] flex items-center justify-center p-6">
      <div className="absolute inset-0 bg-zinc-950/70 backdrop-blur-md" />
      <div className="relative z-[1] w-full max-w-2xl rounded-2xl border border-white/10 bg-zinc-950/90 p-6 text-white shadow-2xl shadow-black/60 backdrop-blur-xl md:p-8">
        {!step ? (
          <>
            <div className="mb-6 text-center">
              <h2 className="text-lg font-semibold tracking-tight">选择动捕模式</h2>
              <p className="mt-1 text-sm text-white/60">
                {current ? "切换会重建场景与模型。" : "先选择模式再开始。可随时切换。"}
              </p>
            </div>
            <div className="grid gap-4 md:grid-cols-2">
              {MODES.map(({ mode, title, description, icon: Icon }) => (
                <button
                  key={mode}
                  type="button"
                  onClick={() => pickMode(mode)}
                  className="group flex flex-col items-start gap-3 rounded-xl border border-white/10 bg-white/5 p-5 text-left transition-colors hover:border-white/30 hover:bg-white/10"
                >
                  <span className="flex size-10 items-center justify-center rounded-lg bg-white/10 text-white transition-colors group-hover:bg-white/20">
                    <Icon className="size-5" />
                  </span>
                  <span className="block">
                    <span className="block text-sm font-semibold">{title}</span>
                    <span className="mt-1 block text-xs leading-relaxed text-white/60">{description}</span>
                  </span>
                  <span className="mt-1 text-xs font-medium text-white/40 transition-colors group-hover:text-white">
                    {current === mode ? "当前模式" : "选择"}
                  </span>
                </button>
              ))}
            </div>
          </>
        ) : (
          <>
            <div className="mb-5 flex items-center justify-between">
              <button
                type="button"
                onClick={() => setStep(null)}
                className="flex items-center gap-1 text-xs text-white/60 transition-colors hover:text-white"
              >
                <ChevronLeft className="size-3.5" />
                返回
              </button>
              <h2 className="text-sm font-semibold tracking-tight">
                {step === "single" ? "选择模型" : "选择左右模型"}
              </h2>
              <span className="w-14" />
            </div>
            <div className="grid gap-4 md:grid-cols-2">
              <div>
                <p className="mb-1.5 text-xs text-white/50">{step === "dual" ? "左侧模型" : "模型"}</p>
                <ModelPicker value={models.left} onPick={(p) => setSide("left", p)} />
              </div>
              {step === "dual" && (
                <div>
                  <p className="mb-1.5 text-xs text-white/50">右侧模型</p>
                  <ModelPicker value={models.right} onPick={(p) => setSide("right", p)} />
                </div>
              )}
            </div>
            <p className="mt-3 text-[11px] leading-relaxed text-white/40">
              当前：{models.left.label}
              {step === "dual" ? ` ＋ ${models.right.label}` : ""}
            </p>
            <div className="mt-5 flex justify-end gap-2">
              <Button
                type="button"
                variant="ghost"
                size="sm"
                className="h-8 text-xs text-white/70 hover:bg-white/10 hover:text-white"
                onClick={() => setStep(null)}
              >
                取消
              </Button>
              <Button
                type="button"
                size="sm"
                className="h-8 bg-white text-xs text-black hover:bg-white/90"
                onClick={confirm}
              >
                {step === "single" ? "开始单人模式" : "开始双人模式"}
              </Button>
            </div>
          </>
        )}
      </div>
    </div>
  )
}
