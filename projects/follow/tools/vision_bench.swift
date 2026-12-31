// Runs ON THE MAC. Times the people/object finders built into macOS (Vision
// framework) on saved robot frames. Nothing to download.
//
//   swiftc -O projects/follow/tools/vision_bench.swift -o /tmp/vision_bench && /tmp/vision_bench [seconds-to-loop]
//
// "right" = overlaps the hand-read person box by half or more (same boxes as vlm_bench.py).
// With a number of seconds it just loops the person finder (to test sharing the Mac with the VLM).
import Foundation
import Vision
import ImageIO

let rec = "pi_reports/rec-180603/"
let truth: [(Int, CGRect)] = [(0, 470, 0, 605, 320), (8, 305, 0, 443, 322), (16, 262, 0, 425, 338), (24, 213, 0, 415, 367),
    (32, 187, 0, 418, 395), (40, 280, 0, 430, 330), (48, 293, 0, 402, 318), (56, 400, 0, 505, 315), (64, 500, 0, 640, 317)]
    .map { ($0.0, CGRect(x: $0.1, y: $0.2, width: $0.3 - $0.1, height: $0.4 - $0.2)) }

func load(_ p: String) -> CGImage {
    let s = CGImageSourceCreateWithURL(URL(fileURLWithPath: p) as CFURL, nil)!
    return CGImageSourceCreateImageAtIndex(s, 0, [kCGImageSourceShouldCacheImmediately: true] as CFDictionary)!
}
func iou(_ a: CGRect, _ b: CGRect) -> Double {
    let i = a.intersection(b); if i.isNull { return 0 }
    let k = i.width * i.height
    return Double(k / (a.width * a.height + b.width * b.height - k))
}
func px(_ r: CGRect) -> CGRect { CGRect(x: r.minX * 640, y: (1 - r.maxY) * 480, width: r.width * 640, height: r.height * 480) }
/// Box around the pixels of a mask, in 640x480 pixels
func maskBox(_ b: CVPixelBuffer) -> CGRect? {
    CVPixelBufferLockBaseAddress(b, .readOnly); defer { CVPixelBufferUnlockBaseAddress(b, .readOnly) }
    let w = CVPixelBufferGetWidth(b), h = CVPixelBufferGetHeight(b), row = CVPixelBufferGetBytesPerRow(b)
    let isFloat = CVPixelBufferGetPixelFormatType(b) == kCVPixelFormatType_OneComponent32Float
    let p = CVPixelBufferGetBaseAddress(b)!
    var x0 = w, x1 = -1, y0 = h, y1 = -1
    for y in 0..<h { for x in 0..<w {
        let on = isFloat ? p.load(fromByteOffset: y * row + x * 4, as: Float.self) > 0.5 : p.load(fromByteOffset: y * row + x, as: UInt8.self) > 127
        if on { x0 = min(x0, x); x1 = max(x1, x); y0 = min(y0, y); y1 = max(y1, y) }
    } }
    if x1 < 0 { return nil }
    let sx = 640.0 / Double(w), sy = 480.0 / Double(h)
    return CGRect(x: Double(x0) * sx, y: Double(y0) * sy, width: Double(x1 - x0 + 1) * sx, height: Double(y1 - y0 + 1) * sy)
}
func ms(_ f: () -> Void) -> Double { let t = DispatchTime.now().uptimeNanoseconds; f(); return Double(DispatchTime.now().uptimeNanoseconds - t) / 1e6 }
func med(_ v: [Double]) -> Double { v.sorted()[v.count / 2] }

typealias Finder = (String, (VNImageRequestHandler) -> [CGRect])
func person(_ conf: Float = 0) -> ([VNObservation]?) -> [CGRect] {
    { ($0 as? [VNDetectedObjectObservation] ?? []).filter { $0.confidence >= conf }.map { px($0.boundingBox) } } }
let finders: [Finder] = [
    ("person boxes, whole body", { h in let r = VNDetectHumanRectanglesRequest(); r.upperBodyOnly = false; try? h.perform([r]); return person()(r.results) }),
    ("person boxes, upper body", { h in let r = VNDetectHumanRectanglesRequest(); r.upperBodyOnly = true; try? h.perform([r]); return person()(r.results) }),
    ("person outline, fast", { h in let r = VNGeneratePersonSegmentationRequest(); r.qualityLevel = .fast; try? h.perform([r]); return r.results?.first.flatMap { maskBox($0.pixelBuffer) }.map { [$0] } ?? [] }),
    ("person outline, balanced", { h in let r = VNGeneratePersonSegmentationRequest(); r.qualityLevel = .balanced; try? h.perform([r]); return r.results?.first.flatMap { maskBox($0.pixelBuffer) }.map { [$0] } ?? [] }),
    ("separate person outlines", { h in let r = VNGeneratePersonInstanceMaskRequest(); try? h.perform([r])
        guard let o = r.results?.first else { return [] }
        return o.allInstances.compactMap { i in (try? o.generateScaledMaskForImage(forInstances: IndexSet(integer: i), from: h)).flatMap(maskBox) } }),
    ("body pose", { h in let r = VNDetectHumanBodyPoseRequest(); try? h.perform([r])
        return (r.results ?? []).compactMap { o in
            let q = ((try? o.recognizedPoints(.all)) ?? [:]).values.filter { $0.confidence > 0.2 }
            guard q.count >= 3 else { return nil }
            let xs = q.map { $0.location.x }, ys = q.map { $0.location.y }
            return px(CGRect(x: xs.min()!, y: ys.min()!, width: xs.max()! - xs.min()!, height: ys.max()! - ys.min()!)) } }),
    ("any foreground objects", { h in let r = VNGenerateForegroundInstanceMaskRequest(); try? h.perform([r])
        guard let o = r.results?.first else { return [] }
        return o.allInstances.compactMap { i in (try? o.generateScaledMaskForImage(forInstances: IndexSet(integer: i), from: h)).flatMap(maskBox) } }),
]
let frames = truth.map { ($0.0, $0.1, load(String(format: "%@%03d-color.jpg", rec, $0.0))) }

if CommandLine.arguments.count > 1, let secs = Double(CommandLine.arguments[1]) {
    var t: [Double] = []; let end = Date().addingTimeInterval(secs); var i = 0
    while Date() < end { let im = frames[i % frames.count].2; i += 1; t.append(ms { _ = finders[0].1(VNImageRequestHandler(cgImage: im)) })
        Thread.sleep(forTimeInterval: max(0, 0.0333 - t.last! / 1000)) }   // like a 30 fps camera
    let s = t.sorted(); print(String(format: "person boxes in a 30 fps loop: %d frames, %.1f fps, median %.1f ms, 95%% under %.1f ms, worst %.1f ms", t.count, Double(t.count) / secs, med(t), s[s.count * 95 / 100], s.last!)); exit(0)
}

func pad(_ s: String, _ n: Int) -> String { s.padding(toLength: n, withPad: " ", startingAt: 0) }
let empty = load(rec + "072-color.jpg")
for (name, f) in finders {
    for _ in 0..<3 { _ = f(VNImageRequestHandler(cgImage: empty)) }      // first calls load the model
    var t: [Double] = [], ok = 0, any = 0, miss: [String] = []
    for _ in 0..<3 { for (k, tr, im) in frames {
        var b: [CGRect] = []; t.append(ms { b = f(VNImageRequestHandler(cgImage: im)) })
        if t.count <= frames.count { let best = b.map { iou($0, tr) }.max() ?? 0; if !b.isEmpty { any += 1 }
            if best >= 0.5 { ok += 1 } else { miss.append(String(format: "%d(%.2f)", k, best)) } }
    } }
    let e = f(VNImageRequestHandler(cgImage: empty)).count
    print(pad(name, 27), String(format: "%5.1f ms  worst %5.1f  right %d/9  something found %d/9  in empty frame: %d ", med(t), t.max()!, ok, any, e), "missed:", miss.joined(separator: " "))
}

// Real footage from just before the bot lost its target: moving robot, blur, mostly legs.
let fm = FileManager.default
for run in ["run-190452", "run-190752"] { for ev in ((try? fm.contentsOfDirectory(atPath: "pi_reports/" + run)) ?? []).sorted() where ev.hasPrefix("event") {
    let d = "pi_reports/\(run)/\(ev)/"
    let fs = ((try? fm.contentsOfDirectory(atPath: d)) ?? []).filter { $0.hasSuffix("color.jpg") }
        .sorted { Double($0.components(separatedBy: "s-")[0])! < Double($1.components(separatedBy: "s-")[0])! }
    var line = ""
    for p in fs { let im = load(d + p); line += finders[0].1(VNImageRequestHandler(cgImage: im)).isEmpty ? "." : "P" }
    print("  ", pad(run + "/" + ev, 32), line)
} }

// Follow one object from frame to frame without knowing what it is
var seq: [Double] = [], good = 0
var track = VNTrackObjectRequest(detectedObjectObservation: VNDetectedObjectObservation(boundingBox: CGRect(x: 494.0 / 640, y: 1 - 347.0 / 480, width: 32.0 / 640, height: 34.0 / 480)))
let sh = VNSequenceRequestHandler()
let person0 = truth[1].1
var ptrack = VNTrackObjectRequest(detectedObjectObservation: VNDetectedObjectObservation(boundingBox: CGRect(x: person0.minX / 640, y: 1 - person0.maxY / 480, width: person0.width / 640, height: person0.height / 480)))
var out = ""
for k in 8..<72 { let im = load(String(format: "%@%03d-color.jpg", rec, k))
    seq.append(ms { try? sh.perform([ptrack], on: im) })
    if let o = ptrack.results?.first as? VNDetectedObjectObservation { ptrack = VNTrackObjectRequest(detectedObjectObservation: o)
        if let tr = truth.first(where: { $0.0 == k }) { out += String(format: " %d:%.2f", k, iou(px(o.boundingBox), tr.1)) } } }
print(pad("follow a given box", 27), String(format: "%5.1f ms  worst %5.1f  overlap by frame:", med(seq), seq.max()!), out)

// How alike do two crops look? smaller = more alike
func print_(_ im: CGImage, _ r: CGRect) -> VNFeaturePrintObservation? { let q = VNGenerateImageFeaturePrintRequest()
    try? VNImageRequestHandler(cgImage: im.cropping(to: r)!).perform([q]); return q.results?.first as? VNFeaturePrintObservation }
let ref = print_(frames[1].2, frames[1].1)!
var tm: [Double] = [], same: [Float] = [], other: [Float] = []
for (_, r, im) in frames { var o: VNFeaturePrintObservation?; tm.append(ms { o = print_(im, r) }); var d: Float = 0; try? ref.computeDistance(&d, to: o!); same.append(d) }
for r in [CGRect(x: 0, y: 0, width: 225, height: 400), CGRect(x: 245, y: 60, width: 105, height: 210), CGRect(x: 425, y: 230, width: 75, height: 120), CGRect(x: 300, y: 340, width: 120, height: 140)] {
    var d: Float = 0; try? ref.computeDistance(&d, to: print_(frames[8].2, r)!); other.append(d) }
print(pad("crop similarity", 27), String(format: "%5.1f ms ", med(tm)), "same person:", same.map { String(format: "%.2f", $0) }.joined(separator: " "), "| other things:", other.map { String(format: "%.2f", $0) }.joined(separator: " "))
