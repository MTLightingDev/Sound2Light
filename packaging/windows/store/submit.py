#!/usr/bin/env python3
"""Submits a new version to the Microsoft Store: the package, and the texts and screenshots of listing.md.

    submit.py --check                      only checks listing.md. Needs no access to the Store.
    submit.py --dry-run <file.msix>        shows what would change. Nothing is created or sent.
    submit.py <file.msix>                  submits it. It goes live as soon as Microsoft approves it.

The access data of Partner Center comes from the environment: STORE_TENANT_ID, STORE_CLIENT_ID and STORE_CLIENT_SECRET.
Setup and rules: README.md. Used by .github/workflows/release.yml.

The API: https://learn.microsoft.com/en-us/windows/uwp/monetize/manage-app-submissions
"""
import argparse
import json
import os
import re
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
PRODUCT_ID = "9N5N133G1KKK"
LANGUAGE = "en-us"
# These can only be changed for tests:
LOGIN_URL = os.environ.get("STORE_LOGIN_URL", "https://login.microsoftonline.com")
API_URL = os.environ.get("STORE_API_URL", "https://manage.devcenter.microsoft.com")
POLL_SECONDS = float(os.environ.get("STORE_POLL_SECONDS", "30"))
# Once a submission has one of these states, Microsoft has accepted it and does the rest:
ACCEPTED = {"PreProcessing", "Certification", "Release", "PendingPublication", "Publishing", "Published"}


class Problem(Exception):
    pass


# ---------------------------------------------------------------- listing.md

def read_listing():
    text = (HERE / "listing.md").read_text(encoding="utf-8")
    sections = {}
    for part in re.split(r"^## ", text, flags=re.M)[1:]:
        title, _, body = part.partition("\n")
        sections[title.strip()] = body

    def block(title):
        match = re.search(r"^```text\n(.*?)\n?^```", sections.get(title, ""), re.S | re.M)
        if not match or not match.group(1).strip():
            raise Problem(f'listing.md has no text under "{title}"')
        return match.group(1).strip()

    screenshots = re.findall(r"^\| `([^`]+\.png)` \| (.+?) \|$", sections.get("Screenshots", ""), re.M)
    listing = {
        "version": (re.search(r"describes version (\d+\.\d+\.\d+)", text) or [None, None])[1],
        "description": block("Description"),
        "releaseNotes": block("What's new in this version"),
        "features": block("Product features").splitlines(),
        "keywords": block("Search terms").splitlines(),
        "screenshots": screenshots,
    }

    # the limits of the Store
    if len(listing["description"]) > 10000:
        raise Problem("The description has more than 10000 characters")
    if len(listing["releaseNotes"]) > 1500:
        raise Problem("What's new has more than 1500 characters")
    if len(listing["features"]) > 20 or any(len(f) > 200 for f in listing["features"]):
        raise Problem("At most 20 product features with 200 characters each are allowed")
    if len(listing["keywords"]) > 7 or any(len(k) > 40 for k in listing["keywords"]):
        raise Problem("At most 7 search terms with 40 characters each are allowed")
    if not 1 <= len(screenshots) <= 10:
        raise Problem("Between 1 and 10 screenshots are needed")
    for name, caption in screenshots:
        if not (HERE / "screenshots" / name).is_file():
            raise Problem(f"Missing screenshot: {name}")
        if len(caption) > 200:
            raise Problem(f"The caption of {name} has more than 200 characters")
    return listing


def app_version():
    text = (HERE / "../../../src/versionInfo.h").read_text(encoding="utf-8")
    return re.search(r'VERSION_STRING = "([\d.]+)"', text).group(1)


def check():
    listing, version = read_listing(), app_version()
    if listing["version"] != version:
        raise Problem(f"listing.md describes version {listing['version']}, but the app has version {version}")
    return listing, version


# ---------------------------------------------------------------- Partner Center

class Store:
    def __init__(self):
        names = ("STORE_TENANT_ID", "STORE_CLIENT_ID", "STORE_CLIENT_SECRET")
        missing = [n for n in names if not os.environ.get(n)]
        if missing:
            raise Problem("Missing access data: " + ", ".join(missing))
        tenant, client, secret = (os.environ[n].strip() for n in names)
        data = urllib.parse.urlencode({
            "grant_type": "client_credentials", "client_id": client, "client_secret": secret,
            "resource": "https://manage.devcenter.microsoft.com"}).encode()
        url = f"{LOGIN_URL}/{urllib.parse.quote(tenant)}/oauth2/token"
        self.token = json.loads(send(urllib.request.Request(url, data), "sign in"))["access_token"]

    def call(self, method, path, body=None):
        headers = {"Authorization": f"Bearer {self.token}", "Content-Type": "application/json"}
        data = json.dumps(body).encode() if body is not None else (b"" if method == "POST" else None)
        url = f"{API_URL}/v1.0/my/applications/{PRODUCT_ID}{path}"
        # Only reading is tried again. Repeating a change could do it twice.
        answer = send(urllib.request.Request(url, data, headers, method=method), f"{method} {path or '/'}",
                      tries=4 if method == "GET" else 1)
        return json.loads(answer) if answer.strip() else {}


def send(request, what, tries=1):
    while True:
        tries -= 1
        try:
            with urllib.request.urlopen(request, timeout=600) as response:
                return response.read()
        except urllib.error.HTTPError as error:
            if tries <= 0 or error.code < 500:
                # the address isn't shown, because the one for uploads contains a key
                raise Problem(f"The Store refused to {what}: {error.code} {error.read().decode(errors='replace')[:2000]}")
        except urllib.error.URLError as error:
            if tries <= 0:
                raise Problem(f"Could not reach the Store to {what}: {error.reason}")
        time.sleep(POLL_SECONDS)


def change(submission, listing, package):
    """Changes the copy of the last submission, and returns the files that have to be uploaded."""
    key = next((k for k in submission["listings"] if k.lower() == LANGUAGE), None)
    if not key:
        raise Problem(f"The Store page has no {LANGUAGE} listing")
    base = submission["listings"][key]["baseListing"]
    for field in ("description", "releaseNotes", "features", "keywords"):
        base[field] = listing[field]

    files = {package.name: package}
    for image in base.get("images") or []:
        if image["imageType"] == "Screenshot":
            image["fileStatus"] = "PendingDelete"
    images = list(base.get("images") or [])
    for name, caption in listing["screenshots"]:
        path = f"screenshots/{listing['version']}/{name}"   # a new name, because the old files are deleted
        images.append({"fileName": path, "fileStatus": "PendingUpload", "description": caption, "imageType": "Screenshot"})
        files[path] = HERE / "screenshots" / name
    base["images"] = images

    for old in submission["applicationPackages"]:
        old["fileStatus"] = "PendingDelete"
    submission["applicationPackages"].append({
        "fileName": package.name, "fileStatus": "PendingUpload",
        "minimumDirectXVersion": "None", "minimumSystemRam": "None"})
    submission["targetPublishMode"] = "Immediate"   # as soon as it is approved
    return files


def upload(url, files):
    with tempfile.TemporaryDirectory() as folder:
        archive = Path(folder) / "submission.zip"
        with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as z:
            for name, path in files.items():
                z.write(path, name)
        # A plus sign in the signature would be read as a space
        request = urllib.request.Request(url.replace("+", "%2B"), archive.read_bytes(), method="PUT", headers={
            "x-ms-blob-type": "BlockBlob", "Content-Type": "application/zip"})
        send(request, "take the files")


def submit(package, dry_run):
    listing, version = check()
    if not re.fullmatch(rf"Sound2Light_{re.escape(version)}_Store\.msix", package.name) or not package.is_file():
        raise Problem(f"Expected the file Sound2Light_{version}_Store.msix, got {package}")

    store = Store()
    app = store.call("GET", "")
    live = app.get("lastPublishedApplicationSubmission")
    if not live:
        raise Problem("The first version has to be submitted by hand in Partner Center")
    published = store.call("GET", f"/submissions/{live['id']}")
    live_versions = [p.get("version", "") for p in published["applicationPackages"]]
    print(f"In the Store: {', '.join(live_versions)}")
    if f"{version}.0" in live_versions:
        print(f"Version {version} is already in the Store. Nothing to do.")
        return

    pending = app.get("pendingApplicationSubmission")
    if pending:
        state = store.call("GET", f"/submissions/{pending['id']}/status")["status"]
        if state in ACCEPTED or state == "CommitStarted":
            waiting = store.call("GET", f"/submissions/{pending['id']}")
            if any(p.get("fileName", "").endswith(package.name) for p in waiting["applicationPackages"]):
                print(f"Version {version} was already submitted, its state is {state}. Nothing to do.")
                return
        # It could be something you are preparing in Partner Center, so it is never deleted from here.
        raise Problem(f"There is another submission that isn't finished ({state}). Publish, cancel or delete it in "
                      "Partner Center, then run this again.")

    if dry_run:
        change(published, listing, package)
        base = next(v for k, v in published["listings"].items() if k.lower() == LANGUAGE)["baseListing"]
        print(json.dumps({"packages": published["applicationPackages"], "listing": base}, indent=2, ensure_ascii=False))
        print("Dry run: nothing was created or sent.")
        return

    submission = store.call("POST", "/submissions")   # a copy of the last published one
    number = submission["id"]
    print(f"Created submission {number}")
    try:
        files = change(submission, listing, package)
        store.call("PUT", f"/submissions/{number}", submission)
        upload(submission["fileUploadUrl"], files)
        print(f"Uploaded {len(files)} files")
        store.call("POST", f"/submissions/{number}/commit")
    except Problem as problem:
        raise Problem(f"{problem}\nThe draft {number} was not submitted. Delete it in Partner Center before you try again.")

    deadline = time.time() + 45 * 60   # the access ends after an hour
    while True:
        answer = store.call("GET", f"/submissions/{number}/status")
        state = answer["status"]
        if state in ACCEPTED:
            break
        if state != "CommitStarted" and state != "PendingCommit":
            raise Problem(f"The Store did not accept submission {number}: {state}\n"
                          + json.dumps(answer.get("statusDetails"), indent=2))
        if time.time() > deadline:
            raise Problem(f"Submission {number} is still being processed. Look at it in Partner Center.")
        time.sleep(POLL_SECONDS)
    print(f"Submitted version {version} to the Microsoft Store (state: {state}). Microsoft reviews it, then it goes live.")


def main():
    parser = argparse.ArgumentParser(description="Submits a new version to the Microsoft Store")
    parser.add_argument("--check", action="store_true", help="only check listing.md")
    parser.add_argument("--dry-run", action="store_true", help="show the changes, but send nothing")
    parser.add_argument("package", nargs="?", type=Path)
    options = parser.parse_args()
    try:
        if options.check:
            print(f"The Store listing for {check()[1]} is complete")
        elif options.package:
            submit(options.package, options.dry_run)
        else:
            parser.error("the package is missing")
    except Problem as problem:
        print(problem, file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
