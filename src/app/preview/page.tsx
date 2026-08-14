import { BUNDLED_MODELS } from "@/lib/models"

export const dynamic = "force-static"

/** Index of every preview page — open /preview, click a link, screenshot the
 *  rendered model into public/models/_previews/{label}.png. */
export default function PreviewIndexPage() {
  return (
    <html lang="zh">
      <head>
        <meta charSet="utf-8" />
        <title>Preview Index</title>
        <style>{`body{background:#111;color:#eee;font:14px/1.6 system-ui,sans-serif;padding:24px;max-width:640px;margin:0 auto} a{color:#7ab8ff;text-decoration:none} a:hover{text-decoration:underline} li{margin:2px 0} h1{font-size:16px}`}</style>
      </head>
      <body>
        <h1>模型预览截图页</h1>
        <p>打开每个链接，模型渲染后截图保存到 public/models/_previews/ 目录（文件名 = 模型 label）。</p>
        <ol>
          {BUNDLED_MODELS.map((m, i) => (
            <li key={m.pmxPath}>
              <a href={`/preview/${i}`} target="_blank">
                {m.label}
              </a>
            </li>
          ))}
        </ol>
      </body>
    </html>
  )
}
