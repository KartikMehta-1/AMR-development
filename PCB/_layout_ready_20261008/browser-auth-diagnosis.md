# Repeated browser sign-in error — bounded diagnosis

Date: 2026-10-09. Read-only diagnosis; no login-setting changes or authentication
attempts made. Do not store or replay authentication codes.

## Evidence

- User reports `This action with HTTP GET is not supported by NextAuth.js`,
  probably appearing when an agent tool runs.
- User-supplied domain/path is `chatgpt.com/api/auth/callback/openai-sidetron`.
  The supplied query included a temporary authorization code/state and was
  deliberately not fetched, replayed or copied into this record.
- Codex desktop logs from 2026-10-08/09 contain gateway OAuth reads and
  `[gateway-oauth] Continuing after ChatGPT sign-in` at 2026-10-08T12:28:16.469Z.
  This establishes a ChatGPT gateway authentication flow, not the exact failing
  trigger. No `openai-sidetron`, `NextAuth`, `openExternal` or `login_required`
  literal matches were found in those dated logs. Ordinary gateway reads did
  not themselves report an error. Separate cloud disconnect/DNS entries do
  not prove the cause of this callback failure.
- A targeted browser-launch/auth-string search in the installed KiCad MCP
  `src` and README found no matching launcher/NextAuth code. The PCB work here
  used local KiCad CLI/native tools and did not open the supplied callback.
- Browser inventory failed twice with helper/kernel errors. No attempt to
  inspect protected browser-session stores, cookies or credential files was made.

## Interpretation and limits

This is a ChatGPT authentication callback failure, not a KiCad schematic error.
A tool-triggered gateway sign-in/retry is plausible given the reported timing
and gateway logs; the specific tool and reason for repetition remain UNVERIFIED.
Do not blame KiCad MCP, an expired cookie, credentials or network configuration
as a confirmed root cause without a time-correlated trace.

NextAuth's documented OAuth callback accepts GET or POST; therefore the error
does **not** establish that a normal OAuth callback should be changed to POST.
An unsupported provider/action or bad routing is possible, but the actual
ChatGPT server configuration is not available locally.
[NextAuth REST API](https://next-auth.js.org/getting-started/rest-api).
OpenAI advises isolating client/server/authentication layers for auth loops;
its public documentation does not document this exact callback/provider error.
[OpenAI plugin troubleshooting](https://developers.openai.com/plugins/deploy/troubleshooting).

## Safe next actions for the user

1. Close the failed callback tab; do not refresh/replay its authorization URL.
2. After saving the PCB work, restart the desktop app and initiate a fresh sign-in
   through the normal app interface if it requests one. Authentication remains
   user-operated; no cookies, credentials or connections were cleared here.
3. If it repeats, record the time, app version and tool/action just before the
   tab opens. Share only domain/path and redacted screenshot/error. Report that
   evidence to OpenAI Support if the normal sign-in flow remains broken.

Diagnosis identifies the failing layer; the recurring sign-in is not fixed or
reproduced under controlled conditions. PCB source work can continue using
local tools independently of that browser callback.
