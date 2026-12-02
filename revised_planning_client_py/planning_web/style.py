"""A small stylesheet for the page, to make the settings easier to read.

Viser has no setting for fonts, spacing or the width of the names beside controls. These rules
rely on how Viser 1.1.1 (pinned in planning_web.Dockerfile) builds its page. A rule that stops
matching after an upgrade does nothing: that part then looks as Viser draws it.
"""

STYLE = '''<style>
/* The names beside controls: normal spacing, readable colour. Viser makes their column narrower
   with each folder level; here every level has the same width. The Profile panel, which holds the
   long names, gets a wider one inside its folders (elsewhere it would shorten the joint sliders). */
.mantine-Flex-root > div:has(> .mantine-Text-root > label) { width: 8.5em !important; }
/* The scroll area of the panel with the mark. */
.mantine-ScrollArea-root:has(.profiles-tab) .mantine-Paper-root[data-with-border]
  .mantine-Flex-root > div:has(> .mantine-Text-root > label) { width: 11em !important; }
.mantine-Text-root:has(> label) { letter-spacing: normal !important; font-size: 0.82em !important;
  overflow-wrap: anywhere; line-height: 1.3em !important; color: var(--mantine-color-text) !important; font-weight: 400 !important; }
/* Rows closer together. */
div:has(> .mantine-Flex-root > div > .mantine-Text-root > label) { padding-bottom: 0.25em !important; }
/* Folder titles take their own line, so that a long one cannot cover what is under it. */
.mantine-Paper-root[data-with-border] > .mantine-Paper-root:first-child { position: static !important;
  transform: none !important; padding: 0.35em 0.6em !important; display: block; }
.mantine-Paper-root[data-with-border] { margin-top: 0.4em !important; margin-bottom: 0.4em !important; }
/* Viser keeps an empty spacer in a closed folder. */
.mantine-Paper-root[data-with-border] > div:nth-child(3) { display: none !important; }
/* A folder inside a folder: a line at the left instead of a second box. */
.mantine-Paper-root[data-with-border] .mantine-Paper-root[data-with-border] {
  border-width: 0 0 0 2px !important; border-radius: 0 !important; }
/* Tables (pair_margins): compact. */
.mantine-Table-table { font-size: 0.75rem !important; margin-bottom: 0.4em; }
.mantine-Table-th, .mantine-Table-td { padding: 0.15em 0.3em !important; overflow-wrap: anywhere; }
/* Three numbers in a row (poses): without the step arrows, which would hide digits at the width of
   a panel. The arrow keys still step. */
.mantine-Flex-root:has(> .mantine-NumberInput-root ~ .mantine-NumberInput-root) { column-gap: 0.25em !important; }
.mantine-Flex-root > .mantine-NumberInput-root ~ .mantine-NumberInput-root .mantine-NumberInput-section,
.mantine-Flex-root > .mantine-NumberInput-root:has(~ .mantine-NumberInput-root) .mantine-NumberInput-section {
  display: none !important; }
.mantine-Flex-root:has(> .mantine-NumberInput-root ~ .mantine-NumberInput-root) input {
  padding: 0 0.2em !important; }
/* The panel names, on the closed strips and above an open panel: bold, larger, full colour. Viser
   writes them sideways on a strip and has no setting for that. */
[data-dock-tab] { font-weight: 700 !important; font-size: 0.95rem !important;
  color: var(--mantine-color-text) !important; opacity: 1 !important; }
[data-dock-tab] * { font-weight: inherit !important; font-size: inherit !important;
  color: inherit !important; }
/* A dialog with a drawing in it: wide. */
.mantine-Modal-content:has(.wide-dialog) { flex: 0 0 min(92vw, 80em) !important; }
</style>'''

PROFILES_TAB_MARK = '<span class="profiles-tab"></span>'  # draws nothing; the rules look for it
