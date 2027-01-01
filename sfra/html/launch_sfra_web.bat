@echo off
rem Launch F28335 SFRA Web Serial host via local HTTP server (no Python/Node/MATLAB required).
cd /d "%~dp0"
echo Starting local server at http://127.0.0.1:18335/ ...
echo Keep this window open while using Web Serial; close it when finished.
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "$url='http://127.0.0.1:18335/';" ^
  "$file=Join-Path (Get-Location) 'index.html';" ^
  "$l=New-Object System.Net.HttpListener;" ^
  "$l.Prefixes.Add($url);" ^
  "try { $l.Start() } catch { Start-Process $url; exit 0 };" ^
  "Start-Process $url;" ^
  "try { while ($l.IsListening) { $ctx=$l.GetContext(); $bytes=[System.IO.File]::ReadAllBytes($file); $ctx.Response.ContentType='text/html; charset=utf-8'; $ctx.Response.ContentLength64=$bytes.Length; $ctx.Response.OutputStream.Write($bytes,0,$bytes.Length); $ctx.Response.OutputStream.Close() } } finally { $l.Stop() }"
