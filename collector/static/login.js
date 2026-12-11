"use strict";
const q = new URLSearchParams(location.search);
const next = q.get("next") || "/";
document.getElementById("next").value = next;
if (next.startsWith("/admin")) document.getElementById("prompt").textContent = "Admin password";
const errors = {
  wrong: "That password didn't work.",
  locked: "Too many tries. Wait 15 minutes and try again.",
};
document.getElementById("error").textContent = errors[q.get("error")] || "";
