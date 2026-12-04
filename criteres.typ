= Liste des critères implémentés
- Section 3.3
  - Modèle co-rotationnel [3 pts]

    *Formules*:
    $
          Psi & = mu * norm(F - R)^2 + 1/2 lambda tr^2 (R^T F - I) \
            P & = 2 mu (F - R) + lambda tr (R^T F - I) R \
            A & = Delta R S + R Delta S \
      Delta R & = R "skew"(2(tr(U) I - U)^(-1) "skew"^(-1)(R^T A)) \
      Delta P & = 2 mu (Delta F - Delta R)
                + lambda tr (R^T F - I) Delta R
                + lambda (Delta R^T F + R^T Delta F) R \
    $

  - Modèle néo-hookéen stable [3 pts]

    *Formules*:
    $
      J & = det(F) \
      alpha & = 1 + mu / lambda - mu / (4 lambda) \
      I_C & = tr(F^T F) \
      Psi & = mu/2 (I_C - 3) - mu (J - alpha)^2 + lambda/2 log (I_C - 1) \
      (partial J)/(partial F) & = mat(; f_1 times f_2 | f_2 times f_0 | f_0 times f_1; ;) in R^(3 times 3) \
      P & = mu (1 - 1/(I_C - 1)) F + lambda (J - lambda) (partial J)/(partial F) \
      Delta (partial J)/(partial F) & = mat(; Delta f_1 times f_2 + f_1 times Delta f_2 | Delta f_2 times f_0 + f_2 times Delta f_0 | Delta f_0 times f_1 + f_0 times Delta f_1; ;) in R^(3 times 3) \
      Delta P & = mu (1 - 1 / (I_C - 1)) Delta F
      + mu 2/(I_C + 1)^2 (F^T Delta F) F
      + lambda tr((partial J)/(partial F) Delta F) (partial J)/(partial F)
      + lambda (J - alpha) Delta (partial J)/(partial F) \
    $
- Section 3.5
  - Hiérarchie de volumes englobants [5 pts]
  - Phase étroite [4 pts]
- Section 3.6
  - Résolution globale des contacts [3 pts]
  - Friction couplée à la normale [3 pts]

    *Formules*:
    $
                       b & = v_"curr" - v_"target" \
      lambda_"candidate" & = lambda_i - S^(-1)_(i i) b \
                       n & = (lambda_"candidate")_x \
                arrow(t) & = vec((lambda_"candidate")_y, (lambda_"candidate")_z) \
                       r & = mu n \
                lambda_i & = cases(
                             vec(n, arrow(t)_x, arrow(t)_y) "lorsque" norm(arrow(t)) <= r,
                             vec(n, (arrow(t) r/norm(arrow(t)))_x, (arrow(t) r/norm(arrow(t)))_y) "sinon"
                           ) \
    $
- Section 3.7
  - Contacts entre rigides 3D [5 pts]
  - Rigidité de la rotation [3 pts]

Nombre total de points: #(3 + 3 + 5 + 4 + 3 + 3 + 5 + 3)

