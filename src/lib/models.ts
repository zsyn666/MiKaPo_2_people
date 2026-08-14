/** Built-in bundled PMX models shipped under /public/models. Each entry is a
 *  directory name on disk and the .pmx it contains (some models ship several
 *  costumes/forms as separate .pmx). The label is shown in the mode/model
 *  picker; the path is what the engine loads. */
export interface BundledModel {
  label: string
  pmxPath: string
  /** Optional hover preview image under /models/_previews/. */
  preview?: string
}

/** A model whose .pmx sits in a subdirectory of its top-level folder. */
const sub = (folder: string, relPath: string, label?: string): BundledModel => ({
  label: label ?? folder,
  pmxPath: `/models/${folder}/${relPath}`,
  preview: `/models/_previews/${label ?? folder}.png`,
})

/** A model whose .pmx sits directly in its top-level folder. */
const dir = (folder: string, pmxFile: string): BundledModel => ({
  label: folder,
  pmxPath: `/models/${folder}/${pmxFile}`,
  preview: `/models/_previews/${folder}.png`,
})

export const BUNDLED_MODELS: BundledModel[] = [
  dir("蝙蝠侠", "Batman.pmx"),
  dir("超人", "Superman (2).pmx"),
  // 春野樱: no .pmx at the folder root — each costume lives in its own subfolder.
  sub("春野樱", "Sakura (battle damaged)/Sakura.pmx", "春野樱·战斗受损"),
  sub("春野樱", "Sakura (everyday clothes)/Sakura.pmx", "春野樱·日常服"),
  sub("春野樱", "Sakura (mission outfit)/Sakura.pmx", "春野樱·任务服"),
  sub("春野樱", "Sakura (mission outfit)/Sakura_. long hair ver.pmx", "春野樱·任务服长发"),
  sub("春野樱", "Sakura (pre-shippuden)/Sakura (pre-shippuden).pmx", "春野樱·疾风传前"),
  sub("春野樱", "Sakura (Road to Ninja)/Sakura.pmx", "春野樱·忍者之路"),
  sub("春野樱", "Sakura (Road to Ninja)/Sakura (without skirt).pmx", "春野樱·忍者之路无裙"),
  sub("春野樱", "Sakura (Schoolgirl)/Sakura.pmx", "春野樱·校服"),
  sub("春野樱", "Sakura (swimsuit)/Sakura.pmx", "春野樱·泳装"),
  sub("春野樱", "Sakura (towel)/Sakura.pmx", "春野樱·浴巾"),
  sub("春野樱", "Sakura (war)/Sakura.pmx", "春野樱·战争"),
  sub("春野樱", "Sakura summer/Sakura.pmx", "春野樱·夏日"),
  sub("大蛇丸", "Orochimaru/Orochimaru-SSB.pmx", "大蛇丸"),
  sub("大蛇丸", "Orochimaru (War)/Orochimaru.pmx", "大蛇丸·战争"),
  dir("钢铁侠", "Ironman.pmx"),
  dir("美国队长", "Captain America.pmx"),
  dir("塞尔凯特", "塞尔凯特.pmx"),
  dir("赛罗", "強力日冕赛罗.pmx"),
  // 赛罗全形态: every form except 弓.pmx (the bow is a prop, not a model).
  sub("赛罗全形态", "黑暗独眼赛罗.pmx", "赛罗·黑暗独眼"),
  sub("赛罗全形态", "黑暗赛罗.pmx", "赛罗·黑暗"),
  sub("赛罗全形态", "強力日冕赛罗.pmx", "赛罗·強力日冕"),
  sub("赛罗全形态", "赛罗带铠甲铠甲可以消失.pmx", "赛罗·带铠甲"),
  sub("赛罗全形态", "闪耀赛罗.pmx", "赛罗·闪耀"),
  sub("赛罗全形态", "训练装甲赛罗.pmx", "赛罗·训练装甲"),
  sub("赛罗全形态", "月神奇跡赛罗.pmx", "赛罗·月神奇跡"),
  dir("闪电侠", "Reverse Flash.pmx"),
  dir("死侍", "Deadpool.pmx"),
  dir("小丑女", "Harley Quinn.pmx"),
  sub("宇智波佐助", "Sasuke (Business suit)/Sasuke.pmx", "佐助·商务装"),
  sub("宇智波佐助", "Sasuke (opened shirt)/Sasuke (Pre-Ems).pmx", "佐助·衬衫"),
  sub("宇智波佐助", "Sasuke (PTS)/Sasuke.pmx", "佐助·疾风传前"),
  sub("宇智波佐助", "Sasuke (School outfit)/Sasuke.pmx", "佐助·校服"),
  sub("宇智波佐助", "Sasuke (Shirtless)/Sasuke.pmx", "佐助·赤膊"),
  sub("宇智波佐助", "Sasuke (swimsuit)/Sasuke.pmx", "佐助·泳装"),
  sub("宇智波佐助", "Sasuke (Young)/Young Sasuke/Young Sasuke.pmx", "佐助·少年"),
  dir("蜘蛛侠 (MVCI)", "Spiderman (MVCI).pmx"),
]

/** The models chosen when entering a mode. Single mode uses index 0 only. */
export interface ModelSelection {
  /** Left / main avatar (single mode uses this too). */
  left: BundledModel
  /** Right avatar — dual mode only. */
  right: BundledModel
}

export const DEFAULT_MODEL_SELECTION: ModelSelection = {
  left: BUNDLED_MODELS.find((m) => m.label === "赛罗") ?? BUNDLED_MODELS[0],
  right: BUNDLED_MODELS.find((m) => m.label === "塞尔凯特") ?? BUNDLED_MODELS[0],
}
