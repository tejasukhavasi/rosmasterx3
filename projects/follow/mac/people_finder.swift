// Runs ON THE MAC. Finds people with macOS's built-in Vision framework.
//
//   swiftc -O projects/follow/mac/people_finder.swift -o projects/follow/mac/people_finder
//
// Reads pictures from stdin, each as a 4-byte little-endian length and then the
// JPEG bytes. Writes one line of JSON per picture:
//   [{"box":[x1,y1,x2,y2], "conf":0..1, "outline":0..1, "print":"<base64 float32>"}, ...]
// "part": true = no person box, only a piece of outline, such as one leg. conf is 0 then.
// box is in pixels. outline = how much of the box the person-outline finder agrees
// with (the box finder alone sometimes takes a table for a person). print = what
// the crop looks like, for telling people apart.
import Foundation
import ImageIO
import Vision

func readExactly(_ n: Int) -> Data? {
    var d = Data()
    while d.count < n {
        let more = FileHandle.standardInput.readData(ofLength: n - d.count)
        if more.isEmpty { return nil }
        d.append(more)
    }
    return d
}

func find(_ im: CGImage) -> [[String: Any]] {
    let W = Double(im.width), H = Double(im.height)
    let boxes = VNDetectHumanRectanglesRequest(); boxes.upperBodyOnly = false
    let outline = VNGeneratePersonSegmentationRequest(); outline.qualityLevel = .fast
    do { try VNImageRequestHandler(cgImage: im).perform([boxes, outline]) } catch { return [] }
    let found = boxes.results ?? []
    let mask = outline.results?.first?.pixelBuffer
    if let m = mask { CVPixelBufferLockBaseAddress(m, .readOnly) }
    defer { if let m = mask { CVPixelBufferUnlockBaseAddress(m, .readOnly) } }

    func agreement(_ r: CGRect) -> Double {
        guard let m = mask, let p = CVPixelBufferGetBaseAddress(m) else { return 0 }
        let w = CVPixelBufferGetWidth(m), h = CVPixelBufferGetHeight(m), row = CVPixelBufferGetBytesPerRow(m)
        var on = 0, all = 0
        for y in max(0, Int(r.minY / H * Double(h)))..<max(1, min(h, Int(ceil(r.maxY / H * Double(h))))) {
            for x in max(0, Int(r.minX / W * Double(w)))..<max(1, min(w, Int(ceil(r.maxX / W * Double(w))))) {
                all += 1
                if p.load(fromByteOffset: y * row + x, as: UInt8.self) > 127 { on += 1 }
            }
        }
        return all == 0 ? 0 : Double(on) / Double(all)
    }
    var out: [[String: Any]] = []
    for o in found {
        let b = o.boundingBox                                        // 0..1, origin bottom left
        let r = CGRect(x: b.minX * W, y: (1 - b.maxY) * H, width: b.width * W, height: b.height * H)
            .integral.intersection(CGRect(x: 0, y: 0, width: W, height: H))
        guard r.width >= 4, r.height >= 4, let crop = im.cropping(to: r) else { continue }
        let look = VNGenerateImageFeaturePrintRequest()
        try? VNImageRequestHandler(cgImage: crop).perform([look])
        guard let f = look.results?.first as? VNFeaturePrintObservation, f.elementType == .float else { continue }
        out.append(["box": [Int(r.minX), Int(r.minY), Int(r.maxX), Int(r.maxY)], "conf": Double(o.confidence),
                    "outline": agreement(r), "print": f.data.base64EncodedString()])
    }
    // Close up there is often nothing but legs, which the box finder misses and the outline
    // finder does not: every piece of outline that is in no box is handed on as a "part".
    for r in pieces(mask, W, H) where !out.contains(where: { covers($0["box"] as! [Int], r) }) {
        guard let crop = im.cropping(to: r) else { continue }
        let look = VNGenerateImageFeaturePrintRequest()
        try? VNImageRequestHandler(cgImage: crop).perform([look])
        guard let f = look.results?.first as? VNFeaturePrintObservation, f.elementType == .float else { continue }
        out.append(["box": [Int(r.minX), Int(r.minY), Int(r.maxX), Int(r.maxY)], "conf": 0.0, "part": true,
                    "outline": agreement(r), "print": f.data.base64EncodedString()])
    }
    return out
}

/// Is most of r inside this box?
func covers(_ b: [Int], _ r: CGRect) -> Bool {
    let i = r.intersection(CGRect(x: b[0], y: b[1], width: b[2] - b[0], height: b[3] - b[1]))
    return !i.isNull && i.width * i.height > 0.4 * r.width * r.height
}

/// The separate pieces of the person outline that are big enough to be a leg.
func pieces(_ mask: CVPixelBuffer?, _ W: Double, _ H: Double) -> [CGRect] {
    guard let m = mask, let p = CVPixelBufferGetBaseAddress(m) else { return [] }
    let w = CVPixelBufferGetWidth(m), h = CVPixelBufferGetHeight(m), row = CVPixelBufferGetBytesPerRow(m)
    var done = [Bool](repeating: false, count: w * h), out: [CGRect] = []
    for start in 0..<(w * h) where !done[start] && p.load(fromByteOffset: start / w * row + start % w, as: UInt8.self) > 127 {
        var todo = [start], n = 0, x0 = w, x1 = 0, y0 = h, y1 = 0
        done[start] = true
        while let i = todo.popLast() {
            let x = i % w, y = i / w
            n += 1; x0 = min(x0, x); x1 = max(x1, x); y0 = min(y0, y); y1 = max(y1, y)
            for (a, b) in [(x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)] where a >= 0 && a < w && b >= 0 && b < h {
                let j = b * w + a
                if !done[j] && p.load(fromByteOffset: b * row + a, as: UInt8.self) > 127 { done[j] = true; todo.append(j) }
            }
        }
        if n * 170 > w * h && (y1 - y0) * 100 > h * 15 && (x1 - x0) * 100 > w * 2 {
            let sx = W / Double(w), sy = H / Double(h)
            out.append(CGRect(x: Double(x0) * sx, y: Double(y0) * sy, width: Double(x1 - x0 + 1) * sx, height: Double(y1 - y0 + 1) * sy)
                .integral.intersection(CGRect(x: 0, y: 0, width: W, height: H)))
        }
    }
    return out
}

while let head = readExactly(4) {
    let n = head.enumerated().reduce(0) { $0 + Int($1.element) << (8 * $1.offset) }
    guard n > 0, n < 20_000_000, let jpg = readExactly(n) else { break }
    autoreleasepool {
        var people: [[String: Any]] = []
        if let s = CGImageSourceCreateWithData(jpg as CFData, nil), let im = CGImageSourceCreateImageAtIndex(s, 0, nil) { people = find(im) }
        FileHandle.standardOutput.write(try! JSONSerialization.data(withJSONObject: people) + Data("\n".utf8))
    }
}
